"""Where does a twin step actually spend its time, CPU or GPU? (measured, not assumed)

Why this exists: training reports device: cuda while the machine looks CPU-bound.  Both are true.  The
twin issues several hundred small kernels per step plus a handful of device-to-host reductions, so a
step is launch-bound: at the batch sizes this project trains with, the GPU is mostly idle and CUDA is
SLOWER than CPU.  Run this before choosing --device or --num-envs.

    python scripts/bench_device_throughput.py

Measured here (RTX 3060, torch 2.10.0+cu128, 2026-09-25, 15 steps each):

    device   envs    ms/step    env-steps/s
       cpu    256       4.89          52326
       cuda   256       8.40          30471
       cpu   1024       7.53         135973
       cuda  1024      10.96          93473
       cpu   1536       8.88         172989
       cuda  1536      10.36         148266
       cpu   2048      10.69         191587
       cuda  2048      10.53         194461
       cpu   8192      21.68         377777
       cuda  8192       8.84         926944

The crossover is the batch size: CPU wins to ~1536 envs, the GPU takes over at 2048 and wins 2.5x at 8192.
The reason is in the profile, not the FLOPs -- a CUDA step issues 678 kernel launches, 12 synchronisations
and 10 device-to-host copies, and only 1.09 ms of its 11.19 ms wall time is kernel execution (9.7 %; 1.63 of
10.85 ms at 8192 envs).  The step is launch-bound, so the GPU idles (nvidia-smi: 0-25 % at 256 envs) while a
single host thread feeds it, and that thread is the CPU load you see.  The same code on ``--device cpu`` runs
on 16 threads at 1599 % CPU.  The lever is ``--num-envs``, not ``--device``.  See
``docs/CPU_VS_GPU_20260925.md`` for the full measurement, including the full-training-loop numbers (C1a/C1b).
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
