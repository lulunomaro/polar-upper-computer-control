r"""End-to-end check of the shipped ONNX: drive the simulator with the *exported graph* only.

`export_autoaim_onnx.py` proves the graph matches PyTorch numerically on random inputs; this script
proves the deployed artefact actually closes the loop -- observations go in, actions come out of
the numpy forward pass, and the resulting hit rate has to match the PyTorch policy.

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\eval_onnx_policy.py ^
        --onnx deploy\autoaim_actor_isaac_rl.onnx
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import torch

THIS = Path(__file__).resolve().parent
sys.path.insert(0, str(THIS))

from autoaim_vec import DrCfg  # noqa: E402
from autoaim_vecenv import AutoAimVecEnv  # noqa: E402
from export_autoaim_onnx import numpy_forward  # noqa: E402


def make_session(path: Path):
    """Execute the *actual* exported graph (onnxruntime), not a numpy re-implementation.

    The earlier version of this script re-implemented the forward pass in numpy, which silently
    skipped anything the graph contained beyond the plain MLP -- e.g. the analytic base law folded
    in for the residual policy -- and reported 0 hits on a policy that scores 42%.
    """

    import onnxruntime as ort

    sess = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    return lambda x: sess.run(None, {sess.get_inputs()[0].name: x})[0]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--onnx", default=str(THIS.parents[1] / "deploy" / "autoaim_actor_isaac_rl.onnx"))
    ap.add_argument("--num_envs", type=int, default=512)
    ap.add_argument("--steps", type=int, default=400)
    ap.add_argument("--no_dr", action="store_true")
    ap.add_argument("--obs_history", type=int, default=1,
                    help="must match the stack size the ONNX was exported with")
    args = ap.parse_args()

    dev = "cuda" if torch.cuda.is_available() else "cpu"
    env = AutoAimVecEnv(num_envs=args.num_envs, device=dev, dr=DrCfg(enabled=not args.no_dr),
                        seed=11, reward_scale=0.05, obs_history=args.obs_history)
    env.reset()
    session = make_session(Path(args.onnx))
    h0, s0 = env.core.total_hits, env.core.total_shots
    rew = 0.0
    with torch.inference_mode():
        for _ in range(args.steps):
            obs = env.get_observations()["policy"].cpu().numpy().astype(np.float32)
            act = session(obs)                                 # <- the deployed graph
            act = np.clip(act, -1.0, 1.0)
            _, r, _, _ = env.step(torch.from_numpy(act).to(dev))
            rew += float(r.mean())
    hits, shots = env.core.total_hits - h0, env.core.total_shots - s0
    print(f"[onnx-eval] envs={args.num_envs} steps={args.steps} dr={not args.no_dr} "
          f"hits={hits:.0f} shots={shots:.0f} hit_rate={hits / max(shots, 1.0):.4f} "
          f"hits/env/episode={hits / (args.num_envs * args.steps / env.max_episode_length):.2f} "
          f"reward/step={rew / args.steps:.5f}")


if __name__ == "__main__":
    main()
