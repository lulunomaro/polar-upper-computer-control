"""How often the twin's new deployment-gate switch actually shuts (goal §22/§24).

The switch exists so the twin scores the world the robot runs: while the *estimated* ring rate stays below
`static_gate_omega` for `static_gate_dwell_s`, the bridge drops the learned correction.  Two numbers decide
whether that rule can do anything in this twin: the fraction of environment-ticks the gate is shut, and the
rate the gate's own channel reads.  Measured 2026-09-26 (128 envs x 3 seeds x 200 ticks):

    spin   0.0: gate shut 61.0% of env-ticks, first shut tick 21, |rate| p50 0.138 p90 0.450
    spin   5.0:  2.8%                        , 21            , |rate| p50 4.927 p90 5.269
    spin  10.0:  3.0%                        , 21            , |rate| p50 9.922 p90 10.265
    spin  20.0:  2.8%                        , 21            , |rate| p50 19.917 p90 20.265

i.e. on a static target the gate is shut most of the time but not always (the twin's own PnP noise pops the
estimate back above 0.5 rad/s, which restarts the 0.2 s dwell), and on a spinning target the only shut ticks
are the cold start every engine and the node share -- not a rule that fires on spin.

    .venv-isaaclab\\Scripts\\python.exe scripts/probe_twin_static_gate.py
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np
import torch

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv


def run(spin: float, steps: int = 200, num_envs: int = 128, seeds=(1, 2, 3),
        dwell: float = 0.2, omega: float = 0.5) -> dict:
    closed_frac, first_close, rates = [], [], []
    for seed in seeds:
        cfg = ChainVecCfg(spin_rad_s=(spin, spin), base_lead="ring_track", near_frac=0.0, far_frac=0.0,
                          static_gate_omega=omega, static_gate_dwell_s=dwell,
                          static_gate_estimator="id", episode_seconds=(steps + 2) / 100.0)
        env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
        env.reset()
        action = np.zeros((num_envs, 4), np.float32)
        action[:, 0] = 0.05
        action[:, 3] = 1.0
        shut = 0
        first = None
        for tick in range(steps):
            env.step(action)
            shut += int(env.gate_closed.sum())
            if first is None and bool(env.gate_closed.any()):
                first = tick + 1
            rates.append(env.gate_est.rate.detach().cpu().numpy())
        closed_frac.append(shut / (steps * num_envs))
        if first is not None:
            first_close.append(first)
    rate = np.concatenate(rates)
    return {"spin": spin, "closed_frac": float(np.mean(closed_frac)),
            "per_seed": [round(float(f), 3) for f in closed_frac],
            "first_close_tick": first_close[:3],
            "abs_rate_p50": float(np.median(np.abs(rate))),
            "abs_rate_p90": float(np.percentile(np.abs(rate), 90)),
            "abs_rate_max": float(np.abs(rate).max())}


def main(argv=None) -> int:
    spins = [float(a) for a in (argv if argv is not None else sys.argv[1:])] or [0.0, 5.0, 10.0, 20.0]
    print(f"{'spin':>6} {'gate shut':>10} {'first shut':>11} {'|rate| p50':>11} {'p90':>8} {'max':>8}")
    for spin in spins:
        row = run(spin)
        print(f"{row['spin']:6.1f} {100 * row['closed_frac']:9.1f}% {str(row['first_close_tick']):>11} "
              f"{row['abs_rate_p50']:11.3f} {row['abs_rate_p90']:8.3f} {row['abs_rate_max']:8.2f}   "
              f"per-seed {row['per_seed']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
