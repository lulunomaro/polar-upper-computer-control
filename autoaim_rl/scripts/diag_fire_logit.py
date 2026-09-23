"""The trigger is a coin flip at 0.5: measure how far the exported fire logit sits from zero.

`DELIVERY_NOTE_20260923.md` carries "fire transfer is seed dependent (v38_s11 fires 0 shots in
MuJoCo)" as an open defect.  If the logit distribution sits within a few hundredths of zero, then
*any* distribution shift (engine noise, latency, frame loss) can flip the whole fire channel off --
which is a calibration problem with a known remedy, not a mysterious seed effect.  This script
measures the distribution in both engines for the same ONNX:

    python scripts/diag_fire_logit.py --onnx exports/actor.onnx
    python scripts/diag_fire_logit.py --onnx exports/actor_v38_track_s11.onnx

The twin side drives the ONNX itself (one hidden state per environment) so the comparison is
ONNX-vs-ONNX, not torch-vs-ONNX.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv          # noqa: E402
from simsim_mujoco.sim2sim_eval import OnnxPolicy, run_scenario             # noqa: E402


class RecordingOnnxPolicy(OnnxPolicy):
    """The exported actor plus a log of every fire logit it produced."""

    def __init__(self, path) -> None:
        super().__init__(path)
        self.logits: list[float] = []

    def __call__(self, obs, valid):  # type: ignore[override]
        mean, logit, self.hidden = self.session.run(
            None, {"obs": obs.reshape(1, -1).astype(np.float32), "hidden_in": self.hidden})
        self.logits.append(float(logit[0]))
        delta = np.clip(mean[0], -self.max_correction, self.max_correction)
        return delta, bool(logit[0] > 0.0 and valid)


def summarize(name: str, logits: list[float]) -> None:
    if not logits:
        print(f"{name:26s} no logits")
        return
    arr = np.asarray(logits, dtype=float)
    print(f"{name:26s} n={arr.size:5d} mean={arr.mean():+.3f} p05={np.percentile(arr, 5):+.3f} "
          f"p50={np.percentile(arr, 50):+.3f} p95={np.percentile(arr, 95):+.3f} "
          f"frac>0={float((arr > 0).mean()):.3f}")


def twin_logits(onnx: str, spin: float, steps: int = 200, num_envs: int = 8,
                base_lead: str = "ring_track", seed: int = 1) -> list[float]:
    import onnxruntime as ort

    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(onnx, sess_options=options, providers=["CPUExecutionProvider"])
    hidden_size = 128
    meta = Path(onnx).with_suffix(".json")
    if meta.exists():
        import json
        hidden_size = int(json.loads(meta.read_text(encoding="utf8")).get("hidden_size", 128))
    hidden = np.zeros((num_envs, 1, hidden_size), np.float32)
    cfg = ChainVecCfg(spin_rad_s=(spin, spin), episode_seconds=steps / ChainVecCfg().control_hz,
                      base_lead=base_lead)
    env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
    env.reset()
    out: list[float] = []
    for _ in range(steps):
        obs = np.asarray(env._obs(), dtype=np.float32)
        action = np.zeros((num_envs, 4), dtype=np.float32)
        for i in range(num_envs):
            mean, logit, hidden[i] = session.run(
                None, {"obs": obs[i:i + 1], "hidden_in": hidden[i:i + 1]})
            action[i, :3] = np.clip(mean[0], -0.5, 0.5)
            action[i, 3] = 1.0 if logit[0] > 0.0 else -1.0
            out.append(float(logit[0]))
        env.step(action)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--onnx", default=str(ROOT / "exports" / "actor.onnx"))
    ap.add_argument("--spin", type=float, default=10.0)
    ap.add_argument("--spin0", type=float, default=0.0)
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--base_lead", default="ring_track")
    args = ap.parse_args(argv)
    print(f"onnx={Path(args.onnx).name}  base_lead={args.base_lead}")
    for spin in (args.spin0, args.spin):
        summarize(f"twin   spin={spin:g}", twin_logits(args.onnx, spin, base_lead=args.base_lead))
        policy = RecordingOnnxPolicy(args.onnx)
        run = run_scenario(spin, policy, seconds=args.seconds, camera_hz=30.0,
                           base_lead=args.base_lead)
        summarize(f"mujoco spin={spin:g}", policy.logits)
        print(f"{'':26s} shots={run['shots']} hits={run['hits']} rate={run['hit_rate']:.3f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
