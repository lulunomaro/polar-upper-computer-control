"""How much room is there above the baselines?  A privileged-aim ceiling (analysis only).

    python scripts/oracle_ceiling.py --spins 0 5 10 15 20

The oracle takes the simulator's *true* plate position and rotation rate, predicts where the plate
will be after the flight time (one fixed-point iteration), cancels the environment's analytic lead and
passes the remainder as its action, firing whenever the gate allows.  It is a **ceiling reference, not
a deployable policy**: goal §3/§5 forbid the Actor from reading the true target state, so the oracle is
only used to answer "is the RL close to the best possible aim, or is there room?".

It shares the environment, the gate and the projectile model with every other measurement here.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from compare_baselines import _constant_velocity, _ring_model, _straight   # noqa: E402
from final_comparison import rl_action_fn                                  # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv         # noqa: E402
from policies.networks import NetworkCfg, RecurrentActorCritic             # noqa: E402


def oracle_action(env: ChainVecEnv, iterations: int = 2):
    """Aim at the *best* plate, predicted forward by the flight time; fire whenever allowed.

    The first version always aimed at plate 0 and scored *worse* than the baselines (0.571 vs 0.699 at
    static) because plate 0 is frequently edge-on or behind -- i.e. the oracle must also choose which
    plate to shoot, exactly like the real tracker's plate association.
    """

    plates, normals = env._plates()
    centre = env.centre[:, None, :]
    omega = (env.spin * env.spin_dir)[:, None, None]
    muzzle = env._muzzle()
    target = plates.clone()
    normal = normals.clone()
    for _ in range(iterations):
        flight = ((target - muzzle[:, None, :]).norm(dim=-1, keepdim=True)
                  / env.bullet_speed[:, None, None])
        theta = omega * flight
        ct, st = torch.cos(theta), torch.sin(theta)
        rel = target - centre
        target = centre + torch.cat((rel[..., :1] * ct - rel[..., 1:2] * st,
                                     rel[..., :1] * st + rel[..., 1:2] * ct,
                                     rel[..., 2:]), dim=-1)
        normal = torch.cat((normal[..., :1] * ct - normal[..., 1:2] * st,
                            normal[..., :1] * st + normal[..., 1:2] * ct,
                            normal[..., 2:]), dim=-1)
    to_muzzle = muzzle[:, None, :] - target
    dist = to_muzzle.norm(dim=-1).clamp_min(1e-6)
    facing = (normal * (to_muzzle / dist[..., None])).sum(-1)
    score = torch.where(facing > 0.3, 1.0 / dist, torch.full_like(dist, -1.0))
    best = score.argmax(dim=-1)
    rows = torch.arange(env.num_envs, device=env.device)
    aim = target[rows, best]
    flight = ((aim - muzzle).norm(dim=-1, keepdim=True) / env.bullet_speed[:, None])
    base = env._base_lead(flight)
    delta = (aim - env.meas[:, :3] - base).clamp(-env.cfg.max_hit_correction_m,
                                                 env.cfg.max_hit_correction_m)
    action = torch.zeros(env.num_envs, 4, device=env.device)
    action[:, :3] = delta
    action[:, 3] = 1.0
    return action.cpu().numpy()


def rollout(cfg: ChainVecCfg, fn, num_envs: int, steps: int, seed: int) -> dict:
    env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
    env.reset()
    info: dict = {}
    for _ in range(steps):
        _, _, _, _, _, info = env.step(fn(env))
    return {"hit_rate": float(info["hit_rate"]), "shots": float(info["shots"]),
            "hits_per_episode": float(info["hits"]), "misses": float(info["misses"])}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--spins", type=float, nargs="+", default=[0.0, 5.0, 10.0, 15.0, 20.0])
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3])
    ap.add_argument("--base_lead", default="ring")
    ap.add_argument("--near_frac", type=float, default=0.0,
                    help="distance-bucket fraction the policy was trained with; the ceiling must be "
                         "measured on the same distribution or the comparison is invalid")
    ap.add_argument("--far_frac", type=float, default=0.0)
    ap.add_argument("--checkpoint", default=None, help="optional policy to score alongside the oracle")
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports" / "oracle_ceiling.json"))
    args = ap.parse_args(argv)
    policy = None
    if args.checkpoint:
        payload = torch.load(args.checkpoint, map_location="cpu", weights_only=False)
        policy = RecurrentActorCritic(NetworkCfg(**payload["network"]))
        policy.load_state_dict(payload["policy"])
        policy.eval()
    rows: dict[str, dict] = {}
    print(f"{'scenario':16s} {'oracle':>8s} {'oracle h/ep':>11s} {'B':>7s} {'E':>7s} "
          f"{'policy':>7s}")
    for spin in args.spins:
        cfg = ChainVecCfg(spin_rad_s=(spin, spin),
                          episode_seconds=args.steps / ChainVecCfg().control_hz,
                          base_lead=args.base_lead,
                          near_frac=args.near_frac, far_frac=args.far_frac)
        oracle = [rollout(cfg, oracle_action, args.num_envs, args.steps, s) for s in args.seeds]
        ring = [rollout(cfg, _ring_model, args.num_envs, args.steps, s) for s in args.seeds]
        envbase = [rollout(cfg, _straight, args.num_envs, args.steps, s) for s in args.seeds]
        entry = {"oracle": {k: float(np.mean([r[k] for r in oracle])) for k in oracle[0]},
                 "baseline_B": {"hit_rate": float(np.mean([r["hit_rate"] for r in ring]))},
                 "E_env_base": {"hit_rate": float(np.mean([r["hit_rate"] for r in envbase]))}}
        policy_rate = None
        if policy is not None:
            runs = [rollout(cfg, rl_action_fn(policy, memory=True), args.num_envs, args.steps, s)
                    for s in args.seeds]
            policy_rate = float(np.mean([r["hit_rate"] for r in runs]))
            entry["policy"] = {"hit_rate": policy_rate}
        rows[f"spin_{spin:g}_rad_s"] = entry
        print(f"{f'spin_{spin:g}_rad_s':16s} {entry['oracle']['hit_rate']:8.3f} "
              f"{entry['oracle']['hits_per_episode']:11.2f} {entry['baseline_B']['hit_rate']:7.3f} "
              f"{entry['E_env_base']['hit_rate']:7.3f} "
              f"{(policy_rate if policy_rate is not None else float('nan')):7.3f}")
    out = Path(args.out)
    out.write_text(json.dumps({"checkpoint": args.checkpoint, "num_envs": args.num_envs,
                               "steps": args.steps, "seeds": args.seeds, "scenarios": rows},
                              indent=2) + "\n", encoding="utf8")
    print(f"[oracle] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
