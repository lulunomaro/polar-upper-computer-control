"""Field tuning: the knobs an operator turns on the robot (friction-wheel offset, gates, clamps).

The point of these tests is that a *constant* offset cannot be trained away -- it is trimmed on
the field -- so the trim path has to be (a) validated, (b) hot-reloadable while the node runs, and
(c) wired into the same observation the policy sees.
"""

from __future__ import annotations

import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "sim2real"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from autoaim_pipeline import OBS_BASE, OBS_DIM, PLATE_FEATURE_DIM, AutoAimPipeline  # noqa: E402
from autoaim_tuning import (FieldTuning, TuningFile, deployment_field_tuning,  # noqa: E402
                            main)


class _StubPolicy:
    """Minimal stand-in for the ONNX session so the pipeline can be exercised without a model."""

    def __init__(self, action) -> None:
        self.action = np.asarray(action, dtype=np.float64)

    def get_inputs(self):
        return [type("Input", (), {"name": "obs"})()]

    def run(self, _outputs, _feeds):
        return [self.action[None, :]]


def _pipe(**kw) -> AutoAimPipeline:
    return AutoAimPipeline(None, None, **kw)


class ValidationTests(unittest.TestCase):
    def test_defaults_are_valid_and_out_of_range_values_are_rejected(self):
        FieldTuning()                                     # must not raise
        for bad in ({"aim_bias_yaw_deg": 40.0}, {"bullet_speed_mps": 0.0},
                    {"lead_time_scale": 5.0}, {"fire_angle_tol_deg": 90.0},
                    {"max_yaw_rate": 99.0}):
            with self.assertRaises(ValueError, msg=str(bad)):
                FieldTuning(**bad)

    def test_non_finite_and_non_numeric_values_are_rejected(self):
        with self.assertRaises(ValueError):
            FieldTuning(aim_bias_pitch_deg=float("nan"))
        with self.assertRaises(TypeError):
            FieldTuning(aim_bias_pitch_deg="0.3")       # type: ignore[arg-type]

    def test_apply_rejects_unknown_names(self):
        with self.assertRaises(KeyError):
            FieldTuning().apply(aim_bias_roll_deg=1.0)

    def test_round_trip_through_dict(self):
        t = FieldTuning().apply(aim_bias_yaw_deg=0.4, bullet_speed_mps=23.5)
        self.assertEqual(FieldTuning.from_dict(t.to_dict()), t)


class TuningFileTests(unittest.TestCase):
    def test_file_is_created_and_picked_up_after_an_external_edit(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "tuning.json"
            store = TuningFile(path)
            self.assertTrue(path.exists())
            self.assertEqual(store.get().aim_bias_yaw_deg, 0.0)
            # simulate the operator editing the file on the robot
            data = json.loads(path.read_text(encoding="utf8"))
            data["aim_bias_yaw_deg"] = 0.55
            path.write_text(json.dumps(data), encoding="utf8")
            import os
            os.utime(path, (path.stat().st_atime + 1, path.stat().st_mtime + 1))
            self.assertAlmostEqual(store.get().aim_bias_yaw_deg, 0.55, places=6)

    def test_set_persists_and_a_bad_value_does_not_touch_the_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "tuning.json"
            store = TuningFile(path)
            store.set(aim_bias_pitch_deg=0.25, fire_angle_tol_deg=2.0)
            self.assertAlmostEqual(store.get().aim_bias_pitch_deg, 0.25, places=6)
            before = path.read_text(encoding="utf8")
            with self.assertRaises(ValueError):
                store.set(aim_bias_pitch_deg=99.0)
            self.assertEqual(path.read_text(encoding="utf8"), before)

    def test_cli_can_set_and_show(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = str(Path(tmp) / "tuning.json")
            self.assertEqual(main(["--file", path, "--set", "aim_bias_yaw_deg=0.3"]), 0)
            self.assertEqual(main(["--file", path, "--show"]), 0)
            self.assertAlmostEqual(TuningFile(path).get().aim_bias_yaw_deg, 0.3, places=6)
            with self.assertRaises(SystemExit):
                main(["--file", path, "--set", "aim_bias_yaw_deg=42"])


class PipelineIntegrationTests(unittest.TestCase):
    """The trims have to reach the *observation the policy sees*, and the gates the command."""

    def _lead(self, p: AutoAimPipeline, t: float = 1.2) -> tuple[float, float]:
        obs = p.build_obs(t, 0.0, 0.0)
        feats = obs[OBS_BASE:OBS_BASE + PLATE_FEATURE_DIM * 4].reshape(4, PLATE_FEATURE_DIM)
        vis = feats[:, 0] > 0.5
        self.assertTrue(vis.any(), "the test target should be visible")
        row = feats[vis][0]
        return float(row[8]), float(row[9])

    def test_aim_bias_shifts_the_lead_features(self):
        plain = _pipe()
        plain.observe_positions([np.array([4.0, 0.0, 0.0])], 1.0, 0.0, 0.0)
        az0, el0 = self._lead(plain)
        biased = _pipe()
        biased.set_tuning(aim_bias_yaw_deg=0.5, aim_bias_pitch_deg=0.2)
        biased.observe_positions([np.array([4.0, 0.0, 0.0])], 1.0, 0.0, 0.0)
        az1, el1 = self._lead(biased)
        # positive yaw bias = aim further left = the observed lead moves right
        self.assertAlmostEqual(az1 - az0, -math.radians(0.5), places=9)
        self.assertAlmostEqual(el1 - el0, -math.radians(0.2), places=9)

    def test_lead_time_scale_scales_the_predicted_lead(self):
        def superelevation(scale: float) -> float:
            p = _pipe()
            p.set_tuning(lead_time_scale=scale)
            p.observe_positions([np.array([4.0, 0.0, 0.0])], 1.0, 0.0, 0.0)
            return abs(self._lead(p, t=1.05)[1])

        # Even a stationary target needs superelevation for the drop, and that grows with the
        # predicted flight time -- this is the knob for "the group lands short/long".
        self.assertGreater(superelevation(1.5), superelevation(1.0) * 1.5)

    def test_rate_scale_and_safety_clamp_reach_the_command(self):
        p = _pipe()
        p.set_tuning(policy_rate_scale=1.0, max_yaw_rate=1.5)
        p.policy = _StubPolicy([0.5, 0.0, -1.0])
        p.observe_positions([np.array([4.0, 0.0, 0.0])], 1.0, 0.0, 0.0)
        self.assertAlmostEqual(p.command(1.05, 0.0, 0.0).yaw_rate, 0.75, places=6)
        p.set_tuning(policy_rate_scale=0.5)
        p.observe_positions([np.array([4.0, 0.0, 0.0])], 1.1, 0.0, 0.0)
        self.assertAlmostEqual(p.command(1.15, 0.0, 0.0).yaw_rate, 0.375, places=6)
        p.set_tuning(max_yaw_rate=0.3)
        self.assertLessEqual(abs(p.command(1.2, 0.0, 0.0).yaw_rate), 0.3 + 1e-9)

    def test_fire_gate_uses_the_aim_error_tolerance(self):
        p = _pipe()
        p.set_tuning(fire_angle_tol_deg=4.0)
        p.policy = _StubPolicy([0.0, 0.0, 1.0])
        p.observe_positions([np.array([4.0, 0.0, 0.0])], 1.0, 0.0, 0.0)
        cmd = p.command(1.05, 0.0, 0.0)
        # At 4 m the only remaining error is the superelevation the fire control needs (~3.4 deg)
        # before the shots land: inside a 4 deg gate, outside a 3 deg one.
        self.assertTrue(cmd.fire)
        self.assertLess(cmd.debug["aim_error_deg"], 4.0)
        # Bore pointing 2 deg away from the target: every tolerance below that must block the shot.
        p.set_tuning(fire_angle_tol_deg=1.0)
        p.observe_positions([np.array([4.0, 0.0, 0.0])], 1.1, 0.0, 0.0)
        cmd2 = p.command(1.15, math.radians(2.0), 0.0)
        self.assertFalse(cmd2.fire)
        self.assertGreater(cmd2.debug["aim_error_deg"], 1.0)

    def test_cooldown_is_the_tuned_value(self):
        p = _pipe()
        p.set_tuning(fire_cooldown_s=0.5, fire_angle_tol_deg=5.0)
        p.policy = _StubPolicy([0.0, 0.0, 1.0])
        p.observe_positions([np.array([4.0, 0.0, 0.0])], 1.0, 0.0, 0.0)
        self.assertTrue(p.command(1.02, 0.0, 0.0).fire)
        p.observe_positions([np.array([4.0, 0.0, 0.0])], 1.1, 0.0, 0.0)
        self.assertFalse(p.command(1.12, 0.0, 0.0).fire)          # still cooling down
        p.observe_positions([np.array([4.0, 0.0, 0.0])], 1.6, 0.0, 0.0)
        self.assertTrue(p.command(1.62, 0.0, 0.0).fire)

    def test_pipeline_reads_a_tuning_file_without_restart(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "tuning.json"
            p = AutoAimPipeline(None, None, tuning_file=path)
            self.assertAlmostEqual(p.tuning.aim_bias_yaw_deg, 0.0, places=6)
            p.set_tuning(aim_bias_yaw_deg=0.4)                     # writes the file
            self.assertAlmostEqual(p.tuning.aim_bias_yaw_deg, 0.4, places=6)
            self.assertAlmostEqual(json.loads(path.read_text(encoding="utf8"))
                                   ["aim_bias_yaw_deg"], 0.4, places=6)


class DeploymentConfigTest(unittest.TestCase):
    """``configs/deployment.yaml`` declares the field-tuning block; it has to actually be consumed.

    Measured 2026-09-25: the yaml had carried ``module``/``file``/``hot_reload``/``defaults`` since it
    was written and nothing read them, so editing the block changed nothing -- the same defect
    ``deployment/safety.load_limits`` fixed for the safety limits.  These tests hold the two ends: the
    declaration is true (the module it names is the one that defines the knobs), and the defaults reach
    a pipeline built through it.
    """

    def test_the_declared_module_is_the_one_that_defines_the_knobs(self):
        config = REPO / "configs" / "deployment.yaml"
        text = config.read_text(encoding="utf8")
        self.assertIn("module: sim2real/autoaim_tuning.py", text)
        self.assertTrue((REPO / "sim2real" / "autoaim_tuning.py").is_file())

    def test_the_defaults_and_the_hot_reload_path_reach_the_pipeline(self):
        defaults, declared = deployment_field_tuning()
        self.assertEqual(declared.name, "tuning.json")
        # platform-neutral: the declared file is /etc/autoaim/tuning.json on the robot
        self.assertEqual(Path(declared).parts[-2:], ("autoaim", "tuning.json"))
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "tuning.json"
            pipeline = AutoAimPipeline.from_deployment_config(None, None, tuning_file=path)
            self.assertEqual(pipeline.tuning, defaults)
            self.assertEqual(pipeline.fire_angle_tol_deg, defaults.fire_angle_tol_deg)
            self.assertEqual(pipeline.yaw_rate_max, defaults.max_yaw_rate)
            pipeline.set_tuning(aim_bias_pitch_deg=0.35)          # persists to that file
            self.assertAlmostEqual(json.loads(path.read_text(encoding="utf8"))["aim_bias_pitch_deg"],
                                   0.35, places=9)

    def test_an_explicit_tuning_file_still_wins_over_the_declared_one(self):
        """A dry run points the store somewhere writable without touching the deployment default."""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "elsewhere.json"
            pipeline = AutoAimPipeline.from_deployment_config(None, None, tuning_file=path)
            pipeline.set_tuning(fire_cooldown_s=0.25)
            self.assertAlmostEqual(json.loads(path.read_text(encoding="utf8"))["fire_cooldown_s"],
                                   0.25, places=9)


if __name__ == "__main__":
    unittest.main()
