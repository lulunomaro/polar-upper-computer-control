"""Goal §25: the exported actor must carry its GRU state and match PyTorch numerically."""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from policies.export import export_actor_onnx  # noqa: E402
from policies.networks import NetworkCfg, RecurrentActorCritic  # noqa: E402


def _policy() -> RecurrentActorCritic:
    torch.manual_seed(0)
    return RecurrentActorCritic(NetworkCfg(obs_dim=21, critic_obs_dim=39, gru_hidden=32,
                                           feature_mlp=(64, 64), critic_mlp=(64, 64),
                                           head_hidden=(16,)))


class OnnxExportTests(unittest.TestCase):
    def test_export_matches_torch_and_carries_hidden_state(self):
        import onnxruntime as ort

        policy = _policy()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "actor.onnx"
            meta = export_actor_onnx(policy, path)
            self.assertTrue(meta["within_tolerance"], meta)
            self.assertFalse(meta["critic_included"])
            self.assertEqual(meta["obs_dim"], 21)
            self.assertEqual(meta["hidden_size"], 32)
            self.assertEqual(len(meta["obs_fields"]), 21)
            sidecar = json.loads(path.with_suffix(".json").read_text(encoding="utf8"))
            self.assertEqual(sidecar["action_layout"][3], "fire_logit")
            self.assertTrue(path.exists() and path.stat().st_size > 1000)

            session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
            rng = np.random.default_rng(1)
            obs = rng.normal(size=(2, 21)).astype(np.float32)
            hidden = np.zeros((1, 2, 32), np.float32)
            # two consecutive steps: the hidden state must actually propagate through the graph
            out1 = session.run(None, {"obs": obs, "hidden_in": hidden})
            obs2 = rng.normal(size=(2, 21)).astype(np.float32)
            out2 = session.run(None, {"obs": obs2, "hidden_in": out1[2]})
            self.assertFalse(np.allclose(out1[2], out2[2]))
            with torch.no_grad():
                mean_t, logit_t, hidden_t = policy.actor_forward(torch.from_numpy(obs2),
                                                                torch.from_numpy(out1[2]))
            np.testing.assert_allclose(out2[0], mean_t.numpy(), atol=1e-5)
            np.testing.assert_allclose(out2[1], logit_t.numpy(), atol=1e-5)
            np.testing.assert_allclose(out2[2], hidden_t.numpy(), atol=1e-5)

    def test_batch_dimension_is_dynamic(self):
        import onnxruntime as ort

        policy = _policy()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "actor.onnx"
            export_actor_onnx(policy, path)
            session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
            for batch in (1, 5):
                obs = np.zeros((batch, 21), np.float32)
                hidden = np.zeros((1, batch, 32), np.float32)
                out = session.run(None, {"obs": obs, "hidden_in": hidden})
                self.assertEqual(out[0].shape, (batch, 3))
                self.assertEqual(out[1].shape, (batch,))
                self.assertEqual(out[2].shape, (1, batch, 32))


if __name__ == "__main__":
    unittest.main()
