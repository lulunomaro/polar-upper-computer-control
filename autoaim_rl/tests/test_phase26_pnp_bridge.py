"""Goal §26/§27: the exported actor driven by a real PnP stream, and the contract it must honour."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from common.interfaces import GimbalObservation, PnPObservation, ShooterObservation  # noqa: E402
from common.observations.builder import ObservationBuilder                          # noqa: E402
from deployment.pnp_bridge import PlateSample, PnpActorBridge                       # noqa: E402
from deployment.pnp_bridge import track_to_sample                                   # noqa: E402

PLATE = np.array([5.0, 0.0, 0.35])


def zero_policy(obs, hidden):
    """Deterministic stand-in for the ONNX actor: no correction, always wants to fire."""

    return np.zeros(3), 1.0, hidden


class ContractTests(unittest.TestCase):
    def test_observation_matches_the_shared_builder_field_for_field(self):
        bridge = PnpActorBridge(policy_fn=zero_policy)
        sample = PlateSample(PLATE, armor_yaw=math.pi, confidence=0.75, capture_t=1.00)
        cmd = bridge.step(1.02, sample, yaw=0.0, pitch=0.03)
        expected = ObservationBuilder().build(
            PnPObservation(timestamp=1.00, target_valid=True, target_id=0, armor_id=0,
                           x=PLATE[0], y=PLATE[1], z=PLATE[2], armor_yaw=math.pi,
                           confidence=float(np.clip(1.0 - np.linalg.norm(PLATE) / 12.0, 0.05, 0.99))),
            GimbalObservation(timestamp=1.02, yaw=0.0, pitch=0.03, yaw_velocity=0.0,
                              pitch_velocity=0.0, imu_yaw_rate=0.0, imu_pitch_rate=0.0),
            ShooterObservation(25.0, 0.01), now=1.02, dt=0.01,
            # the bridge's reset row is zeros like the twin's `prev_action`; it used to write -1.0 into the
            # trigger slot, a value the policy never saw (tests/test_obs_fire_channel.py, 2026-09-26)
            previous_action=np.zeros(4), age_s=0.02)
        self.assertEqual(cmd.obs.shape, (21,))
        np.testing.assert_allclose(cmd.obs, expected, atol=1e-9)

    def test_held_frame_keeps_the_measurement_but_reports_invalid_and_zero_confidence(self):
        bridge = PnpActorBridge(policy_fn=zero_policy)
        bridge.step(1.00, PlateSample(PLATE, math.pi, 0.7, 1.00), yaw=0.0, pitch=0.03)
        held = bridge.step(1.05, None, yaw=0.0, pitch=0.03)
        self.assertAlmostEqual(float(held.obs[6]), 0.0)          # target_valid = 0
        self.assertAlmostEqual(float(held.obs[5]), 0.0)          # confidence = 0
        self.assertGreater(float(held.obs[7]), float(bridge.step(1.03, None, 0.0, 0.03).obs[7]) - 1.0)
        self.assertFalse(held.fire)
        np.testing.assert_allclose(held.obs[0:3], bridge.step(1.06, None, 0.0, 0.03).obs[0:3],
                                   atol=1e-12)                   # the position is *held*, not zeroed

    def test_without_any_measurement_the_bridge_holds_and_never_fires(self):
        bridge = PnpActorBridge(policy_fn=zero_policy)
        cmd = bridge.step(0.5, None, yaw=0.2, pitch=-0.1)
        self.assertEqual(cmd.reason, "no_measurement")
        self.assertFalse(cmd.fire)
        self.assertAlmostEqual(cmd.yaw_ref, 0.2)
        self.assertAlmostEqual(cmd.pitch_ref, -0.1)

    def test_safety_clamps_a_runaway_correction(self):
        bridge = PnpActorBridge(policy_fn=lambda obs, hidden: (np.array([9.0, -9.0, 9.0]), 1.0,
                                                               hidden))
        cmd = bridge.step(1.0, PlateSample(PLATE, math.pi, 0.7, 1.00), yaw=0.0, pitch=0.03)
        self.assertLessEqual(float(np.abs(cmd.delta).max()), 0.5 + 1e-9)

    def test_fire_needs_a_fresh_frame_and_an_aligned_bore(self):
        bridge = PnpActorBridge(policy_fn=zero_policy)
        # first tick: the bore is not yet on the ballistic solution, so the gate is closed
        cmd = bridge.step(1.0, PlateSample(PLATE, math.pi, 0.7, 1.00), yaw=0.0, pitch=0.03)
        self.assertTrue(cmd.tracking)
        self.assertFalse(cmd.fire)
        # second tick: the gimbal has slewed to the commanded reference -> the gate opens
        settled = bridge.step(1.02, PlateSample(PLATE, math.pi, 0.7, 1.02),
                              yaw=cmd.yaw_ref, pitch=cmd.pitch_ref)
        self.assertTrue(settled.fire)
        # and a held frame can never fire, even with the bore aligned
        held = bridge.step(1.03, None, yaw=settled.yaw_ref, pitch=settled.pitch_ref)
        self.assertFalse(held.fire)

    def test_hidden_state_is_carried_between_ticks_and_cleared_on_reset(self):
        def accumulate(obs, hidden):
            return np.zeros(3), 1.0, hidden + 1.0

        bridge = PnpActorBridge(policy_fn=accumulate)
        bridge.step(1.0, PlateSample(PLATE, math.pi, 0.7, 1.00), yaw=0.0, pitch=0.03)
        bridge.step(1.02, PlateSample(PLATE, math.pi, 0.7, 1.02), yaw=0.0, pitch=0.03)
        self.assertAlmostEqual(float(bridge.hidden[0].max()), 2.0)
        bridge.reset()
        self.assertAlmostEqual(float(bridge.hidden[0].max()), 0.0)

    def test_shadow_fields_are_produced_for_the_recorder(self):
        from deployment.pnp_bridge import command_to_shadow_fields

        bridge = PnpActorBridge(policy_fn=zero_policy)
        cmd = bridge.step(1.0, PlateSample(PLATE, math.pi, 0.7, 1.00), yaw=0.0, pitch=0.03)
        fields = command_to_shadow_fields(1.0, PlateSample(PLATE, math.pi, 0.7, 1.00), cmd, 0.1, 0.02,
                                          True)
        self.assertIn("rl_yaw", fields)
        self.assertEqual(fields["rl_fire"], cmd.fire)
        self.assertAlmostEqual(fields["pnp_x"], 5.0)


class _FakeSession:
    """Minimal onnxruntime-like session: fixed correction, fixed logit, echoed hidden."""

    def __init__(self, delta, logit):
        self.delta = np.asarray(delta, dtype=np.float32)
        self.logit = float(logit)

    def run(self, _names, feeds):
        hidden = feeds["hidden_in"]
        return (self.delta.reshape(1, 3).copy(), np.array([self.logit], dtype=np.float32),
                hidden.copy())


class EnsembleBridgeTest(unittest.TestCase):
    """Goal §19/§23: the deployment bridge has to be able to run the measured ensemble."""

    def _bridge(self, members):
        return PnpActorBridge(sessions=[_FakeSession(d, lg) for d, lg in members])

    def test_correction_is_the_member_mean_and_hidden_states_stay_separate(self):
        bridge = self._bridge([([0.2, 0.0, 0.0], 1.0), ([0.4, 0.0, 0.0], 1.0)])
        cmd = bridge.step(1.0, PlateSample(PLATE, math.pi, 0.7, 1.00), yaw=0.0, pitch=0.03)
        self.assertAlmostEqual(float(cmd.delta[0]), 0.3, places=6)
        self.assertEqual(len(bridge.hidden), 2)

    def test_trigger_is_a_majority_vote(self):
        def first_aligned_fire(bridge):
            # the gate needs the bore on the ballistic solution, so warm up one tick first
            warm = bridge.step(1.0, PlateSample(PLATE, math.pi, 0.7, 1.00), yaw=0.0, pitch=0.03)
            return bridge.step(1.02, PlateSample(PLATE, math.pi, 0.7, 1.02),
                               yaw=warm.yaw_ref, pitch=warm.pitch_ref)

        both_open = self._bridge([([0.0, 0.0, 0.0], 1.0), ([0.0, 0.0, 0.0], 0.5)])
        self.assertTrue(first_aligned_fire(both_open).fire)
        one_open = self._bridge([([0.0, 0.0, 0.0], 1.0), ([0.0, 0.0, 0.0], -1.0)])
        self.assertFalse(first_aligned_fire(one_open).fire)

    def test_reset_clears_every_member(self):
        bridge = self._bridge([([0.0, 0.0, 0.0], 1.0), ([0.0, 0.0, 0.0], 1.0)])
        bridge.hidden = [np.ones_like(h) for h in bridge.hidden]
        bridge.reset()
        self.assertTrue(all(float(h.max()) == 0.0 for h in bridge.hidden))


class StaticGateBridgeTest(unittest.TestCase):
    """Goal §24 / `STATIC_GATE_20260924.md`: drop the correction while the target is not rotating."""

    def _bridge(self, gate):
        def pushy(obs, hidden):
            return np.array([0.4, 0.0, 0.0]), 1.0, hidden

        return PnpActorBridge(policy_fn=pushy, static_gate_omega=gate)

    def test_static_target_keeps_the_base_aim(self):
        bridge = self._bridge(1.5)
        t = 0.0
        for _ in range(6):                      # a stationary plate: omega estimate stays ~0
            cmd = bridge.step(t, PlateSample(PLATE, math.pi, 0.7, t), yaw=0.0, pitch=0.03)
            t += 0.03
        self.assertAlmostEqual(float(np.abs(cmd.delta).max()), 0.0, places=9)

    def test_spinning_target_keeps_the_correction(self):
        bridge = self._bridge(1.5)
        t = 0.0
        for k in range(8):
            angle = 6.0 * t                     # a fast ring: omega estimate well above the gate
            pos = np.array([5.0 + 0.32 * math.cos(angle), 0.32 * math.sin(angle), 0.35])
            cmd = bridge.step(t, PlateSample(pos, angle, 0.7, t), yaw=0.0, pitch=0.03)
            t += 0.03
        self.assertGreater(float(np.abs(cmd.delta).max()), 0.1)

    def test_gate_off_by_default(self):
        def pushy(obs, hidden):
            return np.array([0.4, 0.0, 0.0]), 1.0, hidden

        bridge = PnpActorBridge(policy_fn=pushy)
        cmd = bridge.step(0.0, PlateSample(PLATE, math.pi, 0.7, 0.0), yaw=0.0, pitch=0.03)
        self.assertGreater(float(np.abs(cmd.delta).max()), 0.1)


class PipelineAdapterTest(unittest.TestCase):
    """The bridge has to be fed by the robot pipeline's own track objects (goal §26)."""

    class _Track:
        """Stand-in for `sim2real/autoaim_pipeline.PlateTrack` with the two fields it must gain."""

        def __init__(self, **kw):
            self.position = np.array([5.0, 0.5, 0.35])
            self.velocity = np.zeros(3)
            self.stamp = 1.0
            self.age = 0.0
            self.seen = True
            for k, v in kw.items():
                setattr(self, k, v)

    def test_missing_armour_yaw_is_a_loud_error_not_a_guess(self):
        with self.assertRaises(AttributeError):
            track_to_sample(self._Track(), 1.01)

    def test_confidence_defaults_to_the_training_range_proxy(self):
        sample = track_to_sample(self._Track(armor_yaw=0.3), 1.01)
        self.assertIsNotNone(sample)
        self.assertAlmostEqual(sample.confidence,
                               float(np.clip(1.0 - np.linalg.norm([5.0, 0.5, 0.35]) / 12.0, 0.05, 0.99)),
                               places=6)

    def test_unseen_or_stale_tracks_return_none(self):
        self.assertIsNone(track_to_sample(self._Track(armor_yaw=0.0, seen=False), 1.01))
        self.assertIsNone(track_to_sample(self._Track(armor_yaw=0.0, age=0.4), 1.01))

    def test_adapter_output_drives_the_bridge(self):
        bridge = PnpActorBridge(policy_fn=zero_policy)
        cmd = bridge.step(1.01, track_to_sample(self._Track(armor_yaw=math.pi), 1.01),
                          yaw=0.0, pitch=0.03)
        self.assertTrue(cmd.tracking)
        self.assertEqual(cmd.obs.shape, (21,))


class OnnxEndToEndTest(unittest.TestCase):
    ONNX = ROOT / "exports" / "actor.onnx"

    def setUp(self):
        if not self.ONNX.exists():
            self.skipTest("exported actor not present")
        try:
            import onnxruntime  # noqa: F401
        except ImportError:
            self.skipTest("onnxruntime not installed")

    def test_real_onnx_runs_on_a_spinning_plate_stream(self):
        bridge = PnpActorBridge(self.ONNX)
        radius = 0.3205
        fires = 0
        yaw, pitch = 0.0, 0.03
        for k in range(60):
            t = k * 0.01
            angle = 10.0 * t
            pos = np.array([5.0 + radius * math.cos(angle), radius * math.sin(angle), 0.35])
            sample = PlateSample(pos, angle, 0.7, t) if k % 3 == 0 else None
            cmd = bridge.step(t, sample, yaw=yaw, pitch=pitch)
            self.assertTrue(np.isfinite([cmd.yaw_ref, cmd.pitch_ref, cmd.flight_time]).all())
            self.assertEqual(cmd.obs.shape, (21,))
            fires += int(cmd.fire)
            # simple closed loop: the gimbal follows the reference with one tick of lag, which is what
            # the pipeline's PID does -- without it the bore is never within the 3 deg fire gate
            yaw, pitch = cmd.yaw_ref, cmd.pitch_ref
        self.assertGreater(fires, 0)      # the trigger must be able to open on a visible target


class LeadParityTest(unittest.TestCase):
    """The bridge must rebuild the *same* ``ring_track`` base the actor was trained on.

    The actor emits a residual on top of that base, so a base that differs is a task that differs.
    Measured 2026-09-25 (``scripts/probe_lead_parity.py``): the two update rules disagreed by a median
    0.27 m and up to 4.2 m of lead -- against a 0.135 m plate and a +-0.5 m correction limit, i.e. the
    mismatch was larger than everything the actor could add.  Fixing it needed a change on both sides
    (the bridge divided the whole frame advance by one tick and halved the rate on held ticks; the twin
    seeded its EMA from ``dphase / 1 ms`` on the first frame, which took ~24 ticks to wash out).  With
    both fixed the two agree to micrometres over the whole stream, and this test holds that.
    """

    def test_the_rebuilt_base_matches_the_environment_tracker(self):
        from probe_lead_parity import bridge_lead, record, twin_lead

        stream = record(10.0, 120, 1, 1)
        twin_lead_vectors, twin_omega = twin_lead(stream, 1, 0.2)
        bridge_lead_vectors, bridge_omega = bridge_lead(stream, 1, 0.2)
        lead_gap = np.linalg.norm(twin_lead_vectors[:, 0] - bridge_lead_vectors[:, 0], axis=-1)
        omega_gap = np.abs(twin_omega[:, 0] - bridge_omega[:, 0])
        self.assertLess(float(lead_gap.max()), 1e-3,
                        "the rebuilt base drifted from the trained base")
        self.assertLess(float(omega_gap.max()), 1e-2,
                        "the rebuilt rate drifted from the trained rate")


if __name__ == "__main__":
    unittest.main()
