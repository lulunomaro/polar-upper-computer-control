"""Which way should B1's rate channel be produced?  (measured, and the reversal is on purpose)

``B1_ASSOCIATION_LIMITS_20260925.md`` shows the association-only channel cannot follow a reversal
above ``spacing / (4 * dt)`` = 11.78 rad/s at 30 Hz, and the training distribution reverses at
0.15/s up to 20 rad/s.  Three ways out were listed; this measures them on one stream.

The stream keeps the twin's default reversals (that is the whole point) and is scored **per frame
against that frame's true rate**, so a reversal is scored as the sign change it is instead of being
hidden behind a single end-of-episode number.

    python scripts/probe_rate_channel_options.py

* A naive unwrap of the reported yaw      -- the 21-dimensional contract's only option
* the lock-on association (production)    -- no plate identity, continuity only
* the id-carrying channel                 -- ``armor_yaw - index * spacing``, the ring phase, which
                                             is what the real bridge can build because it consumes
                                             the tracker's ``armor_id``

``naive`` is deliberately the *plain* ``RotationRateEstimator`` the harness and the bridge run today;
the other two use ``LockOnRateEstimator``, which owns its own unwrapping.  Feeding the id-derived
phase to the plain estimator instead makes the channel look broken at 20 rad/s (p50 ~30 rad/s) for a
reason that has nothing to do with the id: that estimator folds every sample into +-pi of the newest
one, and a ten-sample window at 20 rad/s spans far more than a turn.

Writes ``evaluation/reports/rate_channel_options.json``.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import torch                                                              # noqa: E402

from common.estimators import IdPhaseEstimator, LockOnRateEstimator, RotationRateEstimator   # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv        # noqa: E402

SPACING = math.pi / 2.0


def collect_with_truth(spin: float, steps: int, num_envs: int, seed: int, dt: float = 0.01):
    """Per-env frames of ``(t, armor_yaw, plate_index, true_signed_spin)``.

    ``meas_plate_index`` is the id of the plate the held measurement came from -- the sampler always
    knew it, and the real bridge has the same information as ``armor_id``.  The true signed spin is
    read from ``spin_dir`` and is used **only here, for scoring**; nothing on the policy side sees it.
    """

    env = ChainVecEnv(num_envs=num_envs,
                      cfg=ChainVecCfg(spin_rad_s=(spin, spin), base_lead="ring_track",
                                      episode_seconds=steps * dt),
                      seed=seed, device="cpu")
    env.reset()
    action = np.zeros((num_envs, 4), np.float32)
    prev_age = env.meas_age.detach().cpu().numpy().copy()
    frames: list[list[tuple]] = [[] for _ in range(num_envs)]
    for _ in range(steps):
        env.step(action)
        age = env.meas_age.detach().cpu().numpy()
        fresh = age < prev_age - 1e-9
        prev_age = age.copy()
        if not fresh.any():
            continue
        t = float(env.t[0])
        index = env.meas_plate_index.detach().cpu().numpy()
        direction = env.spin_dir.detach().cpu().numpy()
        for e in np.nonzero(fresh)[0]:
            if not env.meas_valid[e]:
                continue
            frames[e].append((t, float(env.meas[e, 3]), int(index[e]), float(spin * direction[e])))
    return frames


def score(frames, spin: float, steps: int, envs: int, seed: int) -> dict:
    """p50 |estimate - true rate at that frame| for each way of building the channel."""

    errors = {"naive": [], "lock_on": [], "with_id": []}
    for series in frames:
        if len(series) < 4:
            continue
        naive = RotationRateEstimator()
        lock_on = LockOnRateEstimator()
        with_id = IdPhaseEstimator()
        for t, yaw, index, truth in series:
            naive.update(t, yaw)
            lock_on.update(t, yaw)
            with_id.update(t, yaw, index)
            errors["naive"].append(abs(naive.rate - truth))
            errors["lock_on"].append(abs(lock_on.rate - truth))
            errors["with_id"].append(abs(with_id.rate - truth))
    rows = {}
    for name, values in errors.items():
        if not values:
            rows[name] = {"n": 0, "abs_err_p50": float("nan"), "abs_err_p90": float("nan")}
            continue
        array = np.array(values)
        rows[name] = {"n": int(array.size), "abs_err_p50": float(np.median(array)),
                      "abs_err_p90": float(np.percentile(array, 90))}
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--spins", type=float, nargs="+", default=[0.0, 5.0, 10.0, 20.0])
    ap.add_argument("--steps", type=int, default=400)
    ap.add_argument("--envs", type=int, default=64)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports"
                                         / "rate_channel_options.json"))
    args = ap.parse_args(argv)
    report = {"spins": {}, "note": "reversals left ON (spin_flip_per_s default 0.15/s); "
                                   "scored per frame against that frame's true signed rate"}
    print(f"{'spin':>5} {'channel':>9} {'n':>7} {'p50 |err|':>10} {'p90 |err|':>10}")
    for spin in args.spins:
        frames = collect_with_truth(spin, args.steps, args.envs, args.seed)
        rows = score(frames, spin, args.steps, args.envs, args.seed)
        report["spins"][f"{spin:g}"] = rows
        for name, row in rows.items():
            print(f"{spin:5.1f} {name:>9} {row['n']:7d} {row['abs_err_p50']:10.3f} "
                  f"{row['abs_err_p90']:10.3f}")
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(f"[probe] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
