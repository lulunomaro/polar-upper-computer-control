"""Where does a twin step actually spend its time, CPU or GPU? (measured, not assumed)

Why this exists: training reports device: cuda while the machine looks CPU-bound.  Both are true.  The
twin issues several hundred small kernels per step plus a handful of device-to-host reductions, so a
step is launch-bound: at the batch sizes this project trains with, the GPU is mostly idle and CUDA is
SLOWER than CPU.  Run this before choosing --device or --num-envs.

    python scripts/bench_device_throughput.py

Measured here (RTX 3060, 256 envs): CPU 4.8 ms/step against CUDA 9-10 ms/step, with only about 11 % of
the CUDA wall time being real kernel time (~500 launches and 34 reductions per step).  At 8192 envs the
same GPU wins by roughly 1.8x.  So the lever is the batch size, not the device flag.
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path
import sys

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv      # noqa: E402


def measure(device, num_envs, steps):
    cfg = ChainVecCfg(spin_rad_s=(0.0, 10.0), base_lead="ring_track", far_frac=0.25,
                      episode_seconds=(steps + 2) / 100.0)
    env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=1, device=device)
    env.reset()
    action = np.zeros((num_envs, 4), np.float32)
    action[:, 3] = 1.0
    env.step(action)                                   # warm up
    if str(device).startswith("cuda"):
        torch.cuda.synchronize()
    t0 = time.perf_counter()
    for _ in range(steps):
        env.step(action)
    if str(device).startswith("cuda"):
        torch.cuda.synchronize()
    return (time.perf_counter() - t0) / steps


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--envs", type=int, nargs="+", default=[256, 2048, 8192])
    ap.add_argument("--steps", type=int, default=30)
    ap.add_argument("--devices", nargs="+", default=None,
                    help="default: cpu and, when available, cuda")
    args = ap.parse_args(argv)
    devices = args.devices or (["cpu", "cuda"] if torch.cuda.is_available() else ["cpu"])
    print("torch %s; cuda available: %s" % (torch.__version__, torch.cuda.is_available()))
    print("%6s %6s %10s %14s" % ("device", "envs", "ms/step", "env-steps/s"))
    best = {}
    for device in devices:
        for num_envs in args.envs:
            try:
                per_step = measure(device, num_envs, args.steps)
            except Exception as exc:
                print("%6s %6d   failed: %s: %s" % (device, num_envs, type(exc).__name__, exc))
                continue
            rate = num_envs / per_step
            print("%6s %6d %10.2f %14.0f" % (device, num_envs, per_step * 1e3, rate))
            if num_envs not in best or rate > best[num_envs][1]:
                best[num_envs] = (device, rate)
    print()
    for num_envs in sorted(best):
        device, rate = best[num_envs]
        print("  fastest at %5d envs: %s (%.0f env-steps/s)" % (num_envs, device, rate))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
