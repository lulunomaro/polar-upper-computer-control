"""ONNX export of the actor **with its GRU hidden state** (project goal §25).

The exported graph is ``(obs, hidden_in) -> (aim_mean, fire_logit, hidden_out)``.  The deployment
loop is therefore: build the 21-D observation -> run the graph keeping ``hidden_out`` for the next
tick -> add ``aim_mean`` to the predicted hit point -> ballistic solver -> PID.  No critic is in
the file, so no privileged information can leak into the robot (goal §5).
"""

from __future__ import annotations

import json
import contextlib
import io
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

from common.observations.builder import ObservationBuilder, ObsNormalization

from .networks import RecurrentActorCritic


class _ActorGraph(nn.Module):
    def __init__(self, policy: RecurrentActorCritic) -> None:
        super().__init__()
        self.policy = policy

    def forward(self, obs: torch.Tensor, hidden_in: torch.Tensor):
        mean, logit, hidden_out = self.policy.actor_forward(obs, hidden_in)
        return mean, logit, hidden_out


def export_actor_onnx(policy: RecurrentActorCritic, path: str | Path, opset: int = 17,
                      max_correction_m: float = 0.5, base_lead: str = "") -> dict:
    """Export and numerically verify (torch vs onnxruntime).  Returns the metadata dict."""

    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    policy = policy.to("cpu").eval()
    graph = _ActorGraph(policy)
    obs_dim = policy.cfg.obs_dim
    hidden = policy.hidden_size
    dummy_obs = torch.zeros(1, obs_dim)
    dummy_hidden = torch.zeros(1, 1, hidden)
    # The dynamo exporter logs progress with emoji, which crashes on a GBK console and spams the
    # caller's stdout in any case; the export itself is silent, the *verification* below is what
    # reports anything worth reading.
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        torch.onnx.export(graph, (dummy_obs, dummy_hidden), str(out),
                          input_names=["obs", "hidden_in"],
                          output_names=["aim_mean", "fire_logit", "hidden_out"],
                          dynamic_axes={"obs": {0: "batch"}, "hidden_in": {1: "batch"},
                                        "aim_mean": {0: "batch"}, "fire_logit": {0: "batch"},
                                        "hidden_out": {1: "batch"}},
                          opset_version=opset)
    metadata = {
        "file": out.name,
        "obs_dim": obs_dim,
        "obs_fields": list(ObservationBuilder().field_names),
        "normalization": ObsNormalization().to_dict(),
        "hidden_size": hidden,
        "action_layout": ["mean_dx_m", "mean_dy_m", "mean_dz_m", "fire_logit"],
        "action_note": (f"aim mean is a hit-point correction in metres, clamped to "
                        f"+/-{max_correction_m} m by the safety layer; fire = logit > 0"),
        "deterministic_use": "take aim_mean directly (it is the distribution mean)",
        "critic_included": False,
    }
    if base_lead:
        # goal 0.15 / the deployment side of the task-identity guard: the actor emits a residual on top of
        # this base, so the sidecar has to say which one -- PnpActorBridge verifies it against its own
        # `base_lead` and refuses a mismatch (see common/task_identity.py for the incident)
        metadata["base_lead"] = str(base_lead)
    metadata.update(_verify(policy, out))
    out.with_suffix(".json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf8")
    return metadata


def _verify(policy: RecurrentActorCritic, path: Path) -> dict:
    import onnxruntime as ort

    rng = np.random.default_rng(0)
    obs = rng.normal(size=(3, policy.cfg.obs_dim)).astype(np.float32)
    hidden = rng.normal(size=(1, 3, policy.hidden_size)).astype(np.float32) * 0.1
    with torch.no_grad():
        mean_t, logit_t, hidden_t = policy.actor_forward(torch.from_numpy(obs),
                                                        torch.from_numpy(hidden))
    session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    mean_n, logit_n, hidden_n = session.run(None, {"obs": obs, "hidden_in": hidden})
    errors = {
        "aim_mean_max_abs_error": float(np.abs(mean_n - mean_t.numpy()).max()),
        "fire_logit_max_abs_error": float(np.abs(logit_n - logit_t.numpy()).max()),
        "hidden_max_abs_error": float(np.abs(hidden_n - hidden_t.numpy()).max()),
    }
    errors["within_tolerance"] = bool(max(errors.values()) < 1e-4)
    return errors
