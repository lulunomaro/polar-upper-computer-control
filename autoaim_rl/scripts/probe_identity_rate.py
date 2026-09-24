"""Would a plate-identity-aware rate estimate actually recover the spin? (goal section 3 evidence for B1)

The regime selector report measured that a rate estimated from the observation's sin/cos(armor_yaw) carries
NO information about the true spin (median ~0, +-7 rad/s spread at every spin), and concluded the missing
thing is plate identity: with four identical plates the reported facing jumps by the armour spacing when
the association changes, and the observation has nothing to disambiguate it.  It also notes the robot's own
tracker DOES know the association (the bridge consumes armor_id).

What nobody has measured is whether identity would actually fix the estimate.  This probe answers it inside
the twin, comparing two estimators on the same frame stream at spins 0/5/10/20:

  A  naive      : robust windowed fit of sin/cos(armor_yaw)          -- what the actor can do today
  B  identity   : the angle of the *chosen* plate about the ring centre, with the plate index removed
                  (phase = theta - k*90 deg), robustly fit      -- what an identity-carrying tracker can do

Estimator B uses the twin's own centre and plate index, i.e. it is the ceiling of the "tracker hands the
actor a rate" design rather than a deployable implementation; the point is to decide whether B1 is worth a
contract change at all.

    python scripts/probe_identity_rate.py
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from common.estimators import LockOnRateEstimator                     # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv   # noqa: E402

SPINS = (0.0, 5.0, 10.0, 20.0)


def _chosen_index(env) -> np.ndarray:
    """Mirror `_sample_measurement`'s plate choice (closest plate facing the muzzle)."""
    plates, normals = env._plates()
    muzzle = env._muzzle()
    rel = plates - muzzle[:, None, :]
    rng = rel.norm(dim=-1).clamp_min(1e-3)
    facing = (normals * (-rel / rng[..., None])).sum(-1)
    score = torch.where(facing > 0.3, 1.0 / rng, torch.full_like(rng, -1.0))
    return score.argmax(dim=-1).detach().cpu().numpy()


def collect(spin: float, steps: int, num_envs: int, seed: int, dt: float = 0.01,
            flip_per_s: float | None = None):
    """The twin's (t, reported armour yaw) stream for one spin rate.

    ``flip_per_s=None`` keeps the environment default (0.15/s, i.e. ~45 % of 4 s episodes reverse).
    Pass 0.0 to score an estimator against a *constant* truth: with reversals on, the final estimate
    of a reversed environment is legitimately the opposite sign, and comparing it with ``+spin``
    measures the reversal, not the estimator (see ``B1_ASSOCIATION_LIMITS_20260925.md``).
    """

    cfg = ChainVecCfg(spin_rad_s=(spin, spin), base_lead="ring_track", episode_seconds=steps * dt)
    if flip_per_s is not None:
        cfg.spin_flip_per_s = float(flip_per_s)
    env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
    env.reset()
    action = np.zeros((num_envs, 4), np.float32)
    prev_age = env.meas_age.detach().cpu().numpy().copy()
    yaw_samples: list[list[float]] = [[] for _ in range(num_envs)]
    phase_samples: list[list[float]] = [[] for _ in range(num_envs)]
    normal_samples: list[list[float]] = [[] for _ in range(num_envs)]
    times: list[list[float]] = [[] for _ in range(num_envs)]
    for _ in range(steps):
        env.step(action)
        age = env.meas_age.detach().cpu().numpy()
        fresh = age < prev_age - 1e-9
        prev_age = age.copy()
        if not fresh.any():
            continue
        centre = env.centre.detach().cpu().numpy()
        plates, normals = env._plates()
        plates = plates.detach().cpu().numpy()
        normals = normals.detach().cpu().numpy()
        idx = _chosen_index(env)
        t = float(env.t[0])
        for e in np.nonzero(fresh)[0]:
            if not env.meas_valid[e]:
                continue
            p = plates[e, idx[e]]
            theta = math.atan2(p[1] - centre[e, 1], p[0] - centre[e, 0])
            phase = theta - idx[e] * (math.pi / 2.0)
            yaw_samples[e].append(float(env.meas[e, 3]))
            phase_samples[e].append(phase)
            n = normals[e, idx[e]]
            normal_samples[e].append(math.atan2(n[1], n[0]) - idx[e] * (math.pi / 2.0))
            times[e].append(t)
    return yaw_samples, phase_samples, normal_samples, times


def robust_rate(times, values):
    t = np.asarray(times)
    v = np.asarray(values)
    if len(t) < 4:
        return float("nan")
    v = np.unwrap(v)
    A = np.column_stack([t, np.ones_like(t)])
    coef, *_ = np.linalg.lstsq(A, v, rcond=None)
    resid = v - A @ coef
    keep = np.abs(resid) < 3.0 * (np.median(np.abs(resid)) + 1e-6)
    if keep.sum() < 4:
        return float("nan")
    coef, *_ = np.linalg.lstsq(A[keep], v[keep], rcond=None)
    return float(coef[0])


def associate_continuity(times, angles, spacing=math.pi / 2.0):
    """Phase-locked association: no plate identity needed, only continuity + a running rate.

    Each new detection has 4 candidate phases (its angle modulo the armour spacing).  Pick the one
    closest to the phase predicted from the running rate estimate, then update the rate.  This is what a
    tracker can do on the robot, where the raw `armor_yaw` alone jumps by the spacing.
    """

    t = np.asarray(times, dtype=float)
    a = np.asarray(angles, dtype=float)
    if len(t) < 4:
        return float("nan")
    phase = a[0]
    rate = 0.0
    kept_t = [t[0]]
    kept_p = [phase]
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        if dt <= 0:
            continue
        pred = phase + rate * dt
        base = a[i]
        best, best_err = None, None
        for k in range(-4, 5):
            cand = base + k * spacing
            # keep the candidate within one full turn of the prediction
            cand = pred + (cand - pred + math.pi) % (2.0 * math.pi) - math.pi
            err = abs(cand - pred)
            if best_err is None or err < best_err:
                best, best_err = cand, err
        if best is None:
            continue
        phase = best
        kept_t.append(t[i])
        kept_p.append(phase)
        if len(kept_t) > 2:
            span = kept_t[-1] - kept_t[-3]
            if span > 1e-6:
                rate = (kept_p[-1] - kept_p[-3]) / span
    if len(kept_t) < 4:
        return float("nan")
    A = np.column_stack([kept_t, np.ones_like(kept_t)])
    coef, *_ = np.linalg.lstsq(A, kept_p, rcond=None)
    return float(coef[0])


def lock_on_rate(times, angles) -> float:
    """The production estimator (``common.estimators.LockOnRateEstimator``) on the same stream.

    Columns C and D answer the same question with two different fits: C is the batch least-squares
    over every kept sample (the original probe), D is the windowed fit with MAD rejection that the
    twin and the bridge actually run.  Measuring both is the point -- B1's specification quotes the
    error of the *production* estimator, so the probe has to report it.
    """

    estimator = LockOnRateEstimator()
    for t, angle in zip(times, angles):
        estimator.update(t, angle)
    return float(estimator.rate) if estimator.ready else float("nan")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=400)
    ap.add_argument("--envs", type=int, default=64)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports"
                                         / "identity_rate_probe.json"))
    args = ap.parse_args(argv)
    print(f"{'spin':>5} {'naive p50':>10} {'pos+id p50':>11} {'normal+id p50':>14} "
          f"{'no-id continuity p50':>21} {'its median':>11} {'lock-on p50':>12} {'its median':>11}")
    report = {}
    for spin in SPINS:
        yaw_s, phase_s, normal_s, t_s = collect(spin, args.steps, args.envs, args.seed)
        naive = [robust_rate(t, v) for t, v in zip(t_s, yaw_s)]
        ident = [robust_rate(t, v) for t, v in zip(t_s, phase_s)]
        nrm = [robust_rate(t, v) for t, v in zip(t_s, normal_s)]
        nrm = [v for v in nrm if math.isfinite(v)]
        cont = [associate_continuity(t, v) for t, v in zip(t_s, yaw_s)]
        cont = [v for v in cont if math.isfinite(v)]
        lock = [lock_on_rate(t, v) for t, v in zip(t_s, yaw_s)]
        lock = [v for v in lock if math.isfinite(v)]
        naive = [v for v in naive if math.isfinite(v)]
        ident = [v for v in ident if math.isfinite(v)]
        row = {"naive_median": float(np.median(naive)) if naive else float("nan"),
               "naive_abs_err_p50": float(np.median(np.abs(np.array(naive) - spin))) if naive else float("nan"),
               "identity_median": float(np.median(ident)) if ident else float("nan"),
               "identity_abs_err_p50": float(np.median(np.abs(np.array(ident) - spin))) if ident else float("nan"),
               "normal_median": float(np.median(nrm)) if nrm else float("nan"),
               "normal_abs_err_p50": float(np.median(np.abs(np.array(nrm) - spin))) if nrm else float("nan"),
               "continuity_median": float(np.median(cont)) if cont else float("nan"),
               "continuity_abs_err_p50": (float(np.median(np.abs(np.array(cont) - spin)))
                                          if cont else float("nan")),
               "lockon_median": float(np.median(lock)) if lock else float("nan"),
               "lockon_abs_err_p50": (float(np.median(np.abs(np.array(lock) - spin)))
                                      if lock else float("nan")),
               "n": len(ident)}
        report[f"{spin:g}"] = row
        print(f"{spin:5.1f} {row['naive_abs_err_p50']:10.3f} {row['identity_abs_err_p50']:11.3f} "
              f"{row['normal_abs_err_p50']:14.3f} {row['continuity_abs_err_p50']:21.3f} "
              f"{row['continuity_median']:11.3f} {row['lockon_abs_err_p50']:12.3f} "
              f"{row['lockon_median']:11.3f}")
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(f"[probe] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
