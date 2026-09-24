"""Goal §25/§26: the exported actor runs with carried hidden state, decoupled from the camera."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from deployment.onnx_runtime import OnnxActorRuntime, RateDecoupledRunner  # noqa: E402


class OnnxRuntimeTests(unittest.TestCase):
    ONNX = ROOT / "exports" / "actor_v9_s7.onnx"
    CKPT = ROOT / "checkpoints" / "best_actor_v9_s7.pt"

    def setUp(self):
        if not (self.ONNX.exists() and self.CKPT.exists()):
            self.skipTest("exported actor / checkpoint not present")
        try:
            import onnxruntime  # noqa: F401
        except ImportError:
            self.skipTest("onnxruntime not installed")

    def test_onnx_matches_torch_with_hidden_carried_between_calls(self):
        import torch

        from policies.networks import NetworkCfg, RecurrentActorCritic

        payload = torch.load(self.CKPT, map_location="cpu", weights_only=False)
        policy = RecurrentActorCritic(NetworkCfg(**payload["network"]))
        policy.load_state_dict(payload["policy"])
        policy.eval()
        runtime = OnnxActorRuntime(self.ONNX)
        self.assertTrue(runtime.carries_hidden_state)
        rng = np.random.default_rng(0)
        # actor_forward takes the actor-only hidden tensor, exactly what the ONNX carries
        hidden = torch.zeros(1, 1, policy.hidden_size)
        for _ in range(3):                      # three steps: a zeroed hidden cannot track this
            obs = rng.normal(0.0, 1.0, runtime.meta.obs_dim).astype(np.float32)
            mean_onnx, logit_onnx = runtime.act(obs)
            mean_t, logit_t, hidden = policy.actor_forward(
                torch.from_numpy(obs[None, :]), hidden)
            np.testing.assert_allclose(mean_onnx, mean_t.detach().numpy()[0], atol=1e-5)
            np.testing.assert_allclose(logit_onnx, float(logit_t.detach().numpy()[0]), atol=1e-5)
            np.testing.assert_allclose(runtime.hidden, hidden.detach().numpy(), atol=1e-5)

    def test_reset_zeroes_the_hidden_state(self):
        runtime = OnnxActorRuntime(self.ONNX)
        obs = np.zeros(runtime.meta.obs_dim, np.float32)
        runtime.act(obs)
        self.assertGreater(float(np.abs(runtime.hidden).max()), 0.0)
        runtime.reset()
        self.assertEqual(float(np.abs(runtime.hidden).max()), 0.0)


class DecoupledRateTests(unittest.TestCase):
    ONNX = ROOT / "exports" / "actor_v9_s7.onnx"

    def setUp(self):
        if not self.ONNX.exists():
            self.skipTest("exported actor not present")
        try:
            import onnxruntime  # noqa: F401
        except ImportError:
            self.skipTest("onnxruntime not installed")

    def test_camera_rl_and_pid_rates_are_independent_and_age_grows(self):
        runtime = OnnxActorRuntime(self.ONNX)
        stats = RateDecoupledRunner(runtime).run(1.0, camera_hz=30.0, rl_hz=100.0, pid_hz=1000.0)
        self.assertEqual(stats["rl_ticks"], 100)
        self.assertEqual(stats["pid_ticks"], 1000)
        self.assertLessEqual(abs(stats["camera_frames"] - 30), 1)
        self.assertEqual(stats["rl_ticks"], stats["camera_frames"] + stats["stale_ticks"])
        # the policy keeps running while the frame is stale, and the observation says how stale
        self.assertGreaterEqual(stats["stale_ticks"], 60)
        self.assertGreater(stats["measurement_age_max"], 0.0)

    def test_runtime_feeds_the_training_observation_contract(self):
        """Goal §3: deployment must not re-invent the observation.

        The MuJoCo harness had the same defect this pins down (it fed `target_valid` = "sample not
        too old", ~0.97, against the training twin's ~0.33) and it cost 8 hits per 6 s row in that
        engine -- `evaluation/reports/OBS_CONTRACT_FIX_20260923.md`.
        """

        runtime = OnnxActorRuntime(self.ONNX)
        stats = RateDecoupledRunner(runtime).run(1.0, camera_hz=30.0, rl_hz=100.0, pid_hz=1000.0)
        # 30 camera frames in 100 RL ticks -> the actor is told "fresh" on ~30 % of ticks, not ~100 %
        self.assertAlmostEqual(stats["valid_rate"], 0.30, delta=0.05)
        # confidence follows the training formula clamp(1 - range/12, 0.05, 0.99) = 0.748 at 3.02 m,
        # and is 0 on a held frame (the twin zeroes it too)
        self.assertAlmostEqual(stats["confidence_fresh_mean"], 0.748, delta=0.02)
        self.assertAlmostEqual(stats["confidence_stale_mean"], 0.0, delta=1e-6)


class RuntimeDryRunArtifactTest(unittest.TestCase):
    """The runtime's own behaviour belongs in the delivery record, not only in a console line.

    ``deployment/onnx_runtime.py --out`` writes it (verified bit-identical across runs), and this
    checks the committed artefact against a fresh run so it cannot rot while the export moves on.

    One number in it is worth reading rather than just checking: ``mean_correction_m`` is about 0.42 m
    for a *static* target at 3 m, i.e. 84 % of the 0.5 m contract limit.  That is the same liability the
    offline ablation found (``CORRECTION_SCALE_20260924.md``: the weak rows want k = 0 and the static
    ones are weak), showing up uninvited in the deployment runtime's own smoke test.
    """

    REPORTS = ROOT / "evaluation" / "reports"

    def test_the_committed_dry_run_matches_a_fresh_run(self):
        import json

        from deployment.safety import load_limits

        payload = json.loads((self.REPORTS / "runtime_dry_run.json").read_text(encoding="utf8"))
        policy = OnnxActorRuntime(ROOT / "exports" / "actor.onnx")
        stats = RateDecoupledRunner(policy).run(float(payload["seconds"]), float(payload["camera_hz"]),
                                                float(payload["rl_hz"]))
        for key in ("rl_ticks", "camera_frames", "stale_ticks", "valid_rate", "confidence_fresh_mean",
                    "confidence_stale_mean", "mean_correction_m", "fire_ticks"):
            self.assertAlmostEqual(float(stats[key]), float(payload[key]), places=9, msg=key)
        self.assertEqual(int(payload["obs_dim"]), 21)
        self.assertTrue(payload["carries_hidden"])
        # the correction stays inside the contract limit the safety layer enforces from the config
        limit = load_limits().max_hit_correction_m
        self.assertGreater(float(payload["mean_correction_m"]), 0.0)
        self.assertLessEqual(float(payload["mean_correction_m"]), limit)


if __name__ == "__main__":
    unittest.main()
