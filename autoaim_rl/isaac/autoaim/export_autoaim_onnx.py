r"""Export the trained auto-aim actor to ONNX and verify it numerically without extra deps.

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\export_autoaim_onnx.py \
        --checkpoint logs\isaac_autoaim\<run>\model_600.pt --out deploy\autoaim_actor.onnx

Accepts both checkpoint flavours: the BC warm-start file (``{"actor": ...}``) and an rsl_rl
checkpoint (``{"actor_state_dict": ...}``).  ``onnxruntime`` is not installed on this box, so the
graph is verified by re-reading the exported initializers and running the MLP forward pass in
numpy -- if the export mis-wired a layer the numbers diverge immediately.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import torch

THIS = Path(__file__).resolve().parent
REPO = THIS.parents[1]
sys.path.insert(0, str(THIS))

from tensordict import TensorDict  # noqa: E402

from autoaim_vec import DrCfg, VecAutoAimCore  # noqa: E402


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="ONNX export for the auto-aim actor")
    p.add_argument("--checkpoint", required=True,
                   help="one checkpoint, or a comma-separated list for an ensemble "
                        "(the graph averages their corrections and adds the base law once)")
    p.add_argument("--out", default=str(REPO / "deploy" / "autoaim_actor.onnx"))
    p.add_argument("--hidden", default="256,128,64")
    p.add_argument("--activation", default="elu")
    p.add_argument("--obs_history", type=int, default=1,
                   help="frames stacked in the observation (the exported graph then takes "
                        "obs_dim*K inputs and the deployment must keep the same FIFO)")
    p.add_argument("--residual_aim", action="store_true",
                   help="the actor was trained as a *residual* on top of the analytic fire control: "
                        "fold that base law into the graph so the ONNX stays self-contained")
    p.add_argument("--teacher_k", type=float, default=4.0)
    return p.parse_args()


def build_actor(obs_dim: int, hidden: list[int], activation: str):
    from rsl_rl.models import MLPModel

    core = VecAutoAimCore(2, device="cpu", dr=DrCfg(enabled=False))
    sample = TensorDict({"policy": torch.zeros(2, obs_dim)}, batch_size=[2])
    cfg = {"actor_hidden_dims": hidden, "critic_hidden_dims": hidden, "activation": activation,
           "init_noise_std": 0.02}
    from isaaclab_rl.rsl_rl import RslRlPpoActorCriticCfg, handle_deprecated_rsl_rl_cfg
    from importlib import metadata
    from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg

    d = handle_deprecated_rsl_rl_cfg(
        RslRlOnPolicyRunnerCfg(seed=0, device="cpu", num_steps_per_env=8, max_iterations=1,
                               obs_groups={"actor": ["policy"], "critic": ["policy"]},
                               policy=RslRlPpoActorCriticCfg(**cfg)),
        metadata.version("rsl-rl-lib")).to_dict()
    actor_cfg = {k: v for k, v in d["actor"].items() if k != "class_name"}
    actor = MLPModel(sample, {"actor": ["policy"], "critic": ["policy"]}, "actor", 3, **actor_cfg)
    return core, actor


class _Export(torch.nn.Module):
    def __init__(self, actor, group: str = "policy") -> None:
        super().__init__()
        self.actor = actor
        self.group = group

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return self.actor(TensorDict({self.group: obs}, batch_size=[obs.shape[0]]))


class _ResidualExport(torch.nn.Module):
    """Actor output + the analytic fire-control base law, folded in so the graph is self-contained.

    The base law is exactly what ``autoaim_vecenv.obs_proportional`` does: take the newest frame of
    the observation stack, pick the visible plate whose ballistic lead is closest to the bore, and
    command a proportional rate.  The network only supplies the correction (plus the trigger).
    """

    def __init__(self, actor, group: str, frame_dim: int, n_armor: int, plate_dim: int,
                 k: float) -> None:
        super().__init__()
        self.actor = actor
        self.group = group
        self.frame_dim = frame_dim
        self.n_armor = n_armor
        self.plate_dim = plate_dim
        self.k = k

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        net = self.actor(TensorDict({self.group: obs}, batch_size=[obs.shape[0]]))
        newest = obs[:, -self.frame_dim:]
        feats = newest[:, 7:7 + self.plate_dim * self.n_armor].reshape(
            -1, self.n_armor, self.plate_dim)
        vis = feats[..., 0] > 0.5
        lead_az, lead_el = feats[..., 8], feats[..., 9]
        cost = torch.where(vis, lead_az.abs() + lead_el.abs(),
                           torch.full_like(lead_az, 1e6))
        best = cost.argmin(dim=-1, keepdim=True)
        az = lead_az.gather(1, best).squeeze(1)
        el = lead_el.gather(1, best).squeeze(1)
        none = ~vis.any(dim=-1)
        az = torch.where(none, torch.zeros_like(az), az)
        el = torch.where(none, torch.zeros_like(el), el)
        base = torch.stack(((az * self.k).clamp(-1.0, 1.0), (el * self.k).clamp(-1.0, 1.0)), dim=-1)
        return torch.cat((net[:, :2] + base, net[:, 2:3]), dim=-1)


class _EnsembleExport(torch.nn.Module):
    """Average N residual actors, then add the analytic base law once."""

    def __init__(self, actors: list, group: str, frame_dim: int, n_armor: int, plate_dim: int,
                 k: float) -> None:
        super().__init__()
        self.actors = torch.nn.ModuleList(actors)
        self.group = group
        self.frame_dim = frame_dim
        self.n_armor = n_armor
        self.plate_dim = plate_dim
        self.k = k

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        nets = [a(TensorDict({self.group: obs}, batch_size=[obs.shape[0]])) for a in self.actors]
        mean = torch.stack(nets, dim=0).mean(dim=0)
        newest = obs[:, -self.frame_dim:]
        feats = newest[:, 7:7 + self.plate_dim * self.n_armor].reshape(
            -1, self.n_armor, self.plate_dim)
        vis = feats[..., 0] > 0.5
        lead_az, lead_el = feats[..., 8], feats[..., 9]
        cost = torch.where(vis, lead_az.abs() + lead_el.abs(), torch.full_like(lead_az, 1e6))
        best = cost.argmin(dim=-1, keepdim=True)
        az = torch.where(vis.any(dim=-1, keepdim=True),
                         lead_az.gather(1, best), torch.zeros_like(lead_az[:, :1])).squeeze(1)
        el = torch.where(vis.any(dim=-1, keepdim=True),
                         lead_el.gather(1, best), torch.zeros_like(lead_el[:, :1])).squeeze(1)
        base = torch.stack(((az * self.k).clamp(-1.0, 1.0), (el * self.k).clamp(-1.0, 1.0)), dim=-1)
        return torch.cat((mean[:, :2] + base, mean[:, 2:3]), dim=-1)


def numpy_forward(onnx_path: Path, x: np.ndarray, residual=None) -> np.ndarray:
    """Run the exported graph with numpy: Linear -> activation -> ... -> Linear."""

    import onnx
    from onnx import numpy_helper

    model = onnx.load(str(onnx_path))
    onnx.checker.check_model(model)
    weights = {init.name: numpy_helper.to_array(init) for init in model.graph.initializer}
    act = {n.op_type for n in model.graph.node}
    out = x
    layer = 0
    prefix = "actor.mlp." if "actor.mlp.0.weight" in weights else "mlp."
    while f"{prefix}{layer}.weight" in weights:
        out = out @ weights[f"{prefix}{layer}.weight"].T + weights[f"{prefix}{layer}.bias"]
        if f"{prefix}{layer + 2}.weight" in weights:
            if "Elu" in act:
                out = np.where(out > 0, out, np.expm1(np.minimum(out, 0.0)))
            else:
                out = np.maximum(out, 0.0)
        layer += 2
    if residual is not None:                      # + the analytic base law folded into the graph
        frame_dim, n_armor, plate_dim, k = residual
        newest = x[:, -frame_dim:]
        feats = newest[:, 7:7 + plate_dim * n_armor].reshape(-1, n_armor, plate_dim)
        vis = feats[..., 0] > 0.5
        lead_az, lead_el = feats[..., 8], feats[..., 9]
        cost = np.where(vis, np.abs(lead_az) + np.abs(lead_el), 1e6)
        best = np.argmin(cost, axis=1)
        rows = np.arange(x.shape[0])
        az, el = lead_az[rows, best], lead_el[rows, best]
        none = ~vis.any(axis=1)
        az = np.where(none, 0.0, az)
        el = np.where(none, 0.0, el)
        out = out.copy()
        out[:, 0] += np.clip(az * k, -1.0, 1.0)
        out[:, 1] += np.clip(el * k, -1.0, 1.0)
    return out


def main() -> None:
    args = parse_args()
    hidden = [int(v) for v in args.hidden.split(",")]
    obs_dim = VecAutoAimCore(2, device="cpu", dr=DrCfg(enabled=False)).obs_dim * args.obs_history
    core, _ = build_actor(obs_dim, hidden, args.activation)
    paths = [p.strip() for p in args.checkpoint.split(",") if p.strip()]
    actors = []
    for path in paths:
        ck = torch.load(path, map_location="cpu", weights_only=False)
        sd = ck.get("actor", ck.get("actor_state_dict"))
        if sd is None:
            raise SystemExit(f"no actor weights in {path}: keys={list(ck.keys())}")
        _, a_i = build_actor(obs_dim, hidden, args.activation)
        missing, _unexpected = a_i.load_state_dict(sd, strict=False)
        if any("mlp" in m for m in missing):
            raise SystemExit(f"state dict mismatch in {path}: missing={missing[:5]}")
        for prm in a_i.parameters():
            prm.requires_grad_(False)
        a_i.eval()
        actors.append(a_i)
    actor = actors[0]
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    example = torch.zeros(1, obs_dim)
    core_dims = VecAutoAimCore(2, device="cpu", dr=DrCfg(enabled=False))
    if args.residual_aim and len(actors) > 1:
        export_mod = _EnsembleExport(actors, "policy", core_dims.obs_dim, core_dims.n_armor,
                                     core_dims.plate_feature_dim, args.teacher_k)
    elif args.residual_aim:
        export_mod = _ResidualExport(actor, "policy", core_dims.obs_dim, core_dims.n_armor,
                                     core_dims.plate_feature_dim, args.teacher_k)
    else:
        export_mod = _Export(actor)
    export_mod.eval()
    torch.onnx.export(export_mod, example, str(out_path),
                      input_names=["obs"], output_names=["action"],
                      dynamic_axes={"obs": {0: "batch"}, "action": {0: "batch"}},
                      opset_version=17, dynamo=False)
    with torch.inference_mode():
        x = torch.randn(7, obs_dim)
        ref = export_mod(x).numpy()
    try:
        import onnxruntime as ort

        sess = ort.InferenceSession(str(out_path), providers=["CPUExecutionProvider"])
        got = sess.run(None, {sess.get_inputs()[0].name: x.numpy()})[0]
    except ImportError:                                    # fall back to the numpy re-implementation
        core2 = VecAutoAimCore(2, device="cpu", dr=DrCfg(enabled=False))
        residual_dims = ((core2.obs_dim, core2.n_armor, core2.plate_feature_dim, args.teacher_k)
                         if args.residual_aim else None)
        got = numpy_forward(out_path, x.numpy(), residual_dims)
    err = float(np.abs(ref - got).max())
    sidecar = {
        "checkpoint": str(args.checkpoint),
        "ensemble_size": len(actors),
        "checkpoint_sha256_12": [hashlib.sha256(Path(p).read_bytes()).hexdigest()[:12]
                                 for p in paths],
        "obs_dim": obs_dim, "obs_history": args.obs_history, "action_dim": 3,
        "hidden": hidden, "activation": args.activation,
        "obs_note": ("the observation is the concatenation of the last obs_history frames, oldest "
                     "first (the deployment must keep the same FIFO of per-frame observations)"),
        "obs_layout": [
            "0 yaw_meas(rad, gimbal feedback with zero/install bias + quantisation)",
            "1 pitch_meas(rad)", "2 yaw_rate(rad/s, gyro)", "3 pitch_rate(rad/s)",
            "4 fire_timer(s)", "5 t_normalised", "6 tracking(bool as float)",
            "7..46 4 plates x {visible, az, el, range*0.1, range_rate*0.1, az_rate, el_rate,"
            " age_since_seen, lead_az, lead_el} (all bore-relative)",
            "47..49 previous action",
        ],
        "action_layout": ["yaw_rate_cmd = a0 * axis_max_yaw_rate",
                          "pitch_rate_cmd = a1 * axis_max_pitch_rate",
                          "fire = a2 > 0"],
        "onnx_numpy_max_abs_error": err,
        "git_note": "no git repo in this workspace; hash above pins the checkpoint",
    }
    out_path.with_suffix(".json").write_text(json.dumps(sidecar, indent=2), encoding="utf8")
    print(f"[onnx] wrote {out_path} ({out_path.stat().st_size} bytes), "
          f"numpy-vs-torch max abs error {err:.2e}")
    if err > 1e-4:
        raise SystemExit("ONNX export does not match PyTorch -- refusing to ship it")


if __name__ == "__main__":
    main()
