"""Decompose *why* the aim chain misses: trigger blocks vs bad shots (goal 14/18/35).

A hit rate alone cannot tell "the policy never fires" from "the policy fires and misses".  This
walks the same protocol as ``final_comparison.py`` but also records, per control step:

* fire requests that were dropped by the aim gate, by the measurement being stale/invalid, or by
  the 0.1 s cooldown (the three ways ``fire_ok`` can be false in ``ChainVecEnv.step``);
* how often the gate was open at all, and the tracking-error distribution;
* the size of the hit-point correction the policy asked for.

    python scripts/_diag_fire_gate.py --checkpoint checkpoints/best_actor_v2.pt --spins 0 10 20
    python scripts/_diag_fire_gate.py --baseline ring --spins 0 10 20
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv          # noqa: E402
from policies.networks import NetworkCfg, RecurrentActorCritic              # noqa: E402
from compare_baselines import _constant_velocity, _ring_model               # noqa: E402
from final_comparison import rl_action_fn                                   # noqa: E402


def evaluate(cfg: ChainVecCfg, fn, num_envs: int, steps: int, seed: int,
             zero_delta: bool = False, info_out: dict | None = None) -> dict:
    env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
    env.reset()
    req = blocked_gate = blocked_invalid = blocked_timer = spawned = 0
    open_steps = valid_steps = total = 0
    track_hist: list[np.ndarray] = []
    delta_hist: list[float] = []
    delta_signed: list[np.ndarray] = []
    for _ in range(steps):
        action = np.asarray(fn(env))
        if zero_delta:
            action = action.copy()
            action[:, :3] = 0.0        # keep the learned trigger, throw the aim correction away
        fire_req = action[:, 3] > 0.0
        track = env.tracking_error_deg.detach().cpu().numpy()
        valid = env.meas_valid.detach().cpu().numpy()
        timer_ok = env.fire_timer.detach().cpu().numpy() <= 0.0
        gate = track <= cfg.fire_gate_tol_deg
        req += int(fire_req.sum())
        open_steps += int((gate & valid).sum())
        valid_steps += int(valid.sum())
        total += int(fire_req.size)
        blocked_gate += int((fire_req & ~gate).sum())
        blocked_invalid += int((fire_req & gate & ~valid).sum())
        blocked_timer += int((fire_req & gate & valid & ~timer_ok).sum())
        track_hist.append(track[valid] if valid.any() else np.zeros(0, dtype=np.float32))
        delta_hist.append(float(np.abs(action[:, :3]).mean()))
        delta_signed.append(action[:, :3].mean(axis=0))
        before = float(env.shots.sum())
        _, _, _, _, _, info = env.step(action)
        # step() resets the truncated envs at the end of the episode, which zeroes the whole shots
        # counter; clamp so the episode-ending reset cannot cancel the spawns counted earlier.
        spawned += int(max(0.0, float(env.shots.sum()) - before))
    track = np.concatenate(track_hist) if track_hist else np.zeros(1, dtype=np.float32)
    if info_out is not None:
        info_out.clear()
        info_out.update(info)
    return {
        "hit_rate": float(info["hit_rate"]),
        "shots": float(info["shots"]),
        "hits": float(info["hits"]),
        "misses": float(info["misses"]),
        "fire_requests": req / num_envs,
        "spawned": spawned / num_envs,
        "blocked_gate": blocked_gate / num_envs,
        "blocked_invalid": blocked_invalid / num_envs,
        "blocked_timer": blocked_timer / num_envs,
        "gate_open_frac": open_steps / max(total, 1),
        "valid_frac": valid_steps / max(total, 1),
        "track_p50_deg": float(np.percentile(track, 50)),
        "track_p90_deg": float(np.percentile(track, 90)),
        "mean_abs_correction_m": float(np.mean(delta_hist)),
        "mean_correction_xyz_m": np.mean(delta_signed, axis=0).tolist() if delta_signed else [0, 0, 0],
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint")
    ap.add_argument("--baseline", choices=("cv", "ring"))
    ap.add_argument("--spins", type=float, nargs="+", default=[0.0, 10.0, 20.0])
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no_memory", action="store_true")
    ap.add_argument("--base_lead", default="cv", choices=("cv", "ring", "none"),
                    help="must match training, otherwise the correction is measured on the wrong task")
    ap.add_argument("--zero_delta", action="store_true",
                    help="ablation: keep the learned trigger, force the hit-point correction to 0")
    args = ap.parse_args(argv)
    if (args.checkpoint is None) == (args.baseline is None):
        ap.error("pass exactly one of --checkpoint / --baseline")
    if args.checkpoint:
        payload = torch.load(args.checkpoint, map_location="cpu", weights_only=False)
        policy = RecurrentActorCritic(NetworkCfg(**payload["network"]))
        policy.load_state_dict(payload["policy"])
        policy.eval()
        make_fn = lambda: rl_action_fn(policy, memory=not args.no_memory)
        label = f"rl:{Path(args.checkpoint).stem}" + (" (no-memory)" if args.no_memory else "")
    else:
        make_fn = lambda: (_ring_model if args.baseline == "ring" else _constant_velocity)
        label = f"baseline:{args.baseline}"
    print(f"{label}  envs={args.num_envs} steps={args.steps} seed={args.seed}")
    print(f"{'spin':>6} {'hit':>6} {'shots':>6} {'hits':>6} {'req':>7} {'spawn':>7} "
          f"{'blk_gate':>9} {'blk_inv':>8} {'blk_tim':>8} {'gate_open':>10} {'valid':>7} "
          f"{'p50deg':>7} {'p90deg':>7} {'|dx|m':>7}")
    last_info: dict = {}
    for spin in args.spins:
        cfg = ChainVecCfg(spin_rad_s=(spin, spin),
                          episode_seconds=args.steps / ChainVecCfg().control_hz,
                          base_lead=args.base_lead)
        r = evaluate(cfg, make_fn(), args.num_envs, args.steps, args.seed,
                     zero_delta=args.zero_delta, info_out=last_info)
        print(f"{spin:6.0f} {r['hit_rate']:6.3f} {r['shots']:6.2f} {r['hits']:6.2f} "
              f"{r['fire_requests']:7.1f} {r['spawned']:7.1f} {r['blocked_gate']:9.1f} "
              f"{r['blocked_invalid']:8.1f} {r['blocked_timer']:8.1f} {r['gate_open_frac']:10.3f} "
              f"{r['valid_frac']:7.3f} {r['track_p50_deg']:7.2f} {r['track_p90_deg']:7.2f} "
              f"{r['mean_abs_correction_m']:7.3f}")
        print(f"       mean correction xyz = "
              f"{np.round(r['mean_correction_xyz_m'], 3).tolist()} m  (bias, not magnitude)")
    if "reward_hit" in last_info:
        print("[diag] reward components (episode totals, scaled):")
        for key in sorted(k for k in last_info if k.startswith("reward_")):
            print(f"       {key:22s} {last_info[key]: .4f}")
        print(f"       time_to_first_hit_s    "
              f"{last_info.get('time_to_first_hit_s', float('nan')):.3f}"
              f"   first_hit_fraction {last_info.get('first_hit_fraction', float('nan')):.3f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
