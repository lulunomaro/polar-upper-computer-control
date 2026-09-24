"""Ensemble of exported actors: does averaging the surviving seeds beat any single one? (goal §19/§23)

Every recipe in this workstream is bimodal across seeds (`SEED_VARIANCE_20260924.md`: the far-bucket
family scored 28.40 / 25.41 / 23.86 / 8.41 hits per episode on four seeds), and the deployment stack
already ships an ensemble for its own contract (`deploy/autoaim_actor_ensemble_v11.onnx`).  This script
measures whether the same trick helps here: it rolls several checkpoints in one environment, threads
each member's GRU hidden state independently, and combines them per control step --

    correction = mean (or median) of the members' corrections
    trigger    = majority vote of the members' fire logits (still gated by a fresh frame)

and reports the members and the ensemble on the same scenarios.

    python scripts/eval_ensemble.py --checkpoints checkpoints/best_actor.pt \
        checkpoints/best_actor_v44_far_s7.pt checkpoints/best_actor_v45_far_s5.pt \
        --base_lead ring_track --out evaluation/reports/eval_ensemble_track.json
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
from eval_checkpoint import load_policy, rollout                          # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg                     # noqa: E402


def ensemble_action_fn(policies, combine: str = "mean"):
    """Members' hidden states are threaded independently; the action is combined per control step."""

    state = {"hidden": None, "last_step": None}

    def fn(env):
        obs = torch.as_tensor(env._obs(), dtype=torch.float32)
        n = obs.shape[0]
        if state["hidden"] is None:
            # initial_hidden returns (actor, critic); only the actor half goes to deployment
            state["hidden"] = [p.initial_hidden(n, obs.device)[0] for p in policies]
        steps = env.step_count.detach().cpu()
        if state["last_step"] is not None:
            # an env whose counter went backwards just hit truncation and must forget
            keep = (1.0 - (steps < state["last_step"]).to(torch.float32)).reshape(1, -1, 1)
            state["hidden"] = [h * keep for h in state["hidden"]]
        state["last_step"] = steps
        means, votes = [], []
        with torch.no_grad():
            for i, policy in enumerate(policies):
                mean, logit, hidden = policy.actor_forward(obs, state["hidden"][i])
                state["hidden"][i] = hidden
                means.append(mean)
                votes.append((logit.reshape(-1) > 0.0).float())
        stacked = torch.stack(means, dim=0)                     # (members, envs, 3)
        delta = stacked.mean(dim=0) if combine == "mean" else stacked.median(dim=0).values
        majority = (torch.stack(votes, dim=0).mean(dim=0) > 0.5).float()
        return torch.cat((delta, majority[:, None] * 2.0 - 1.0), dim=-1).numpy()

    return fn


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoints", nargs="+", required=True)
    ap.add_argument("--base_lead", default="ring_track",
                    choices=("cv", "ring", "ring_track", "none"))
    ap.add_argument("--spins", type=float, nargs="+", default=[0.0, 5.0, 10.0, 15.0, 20.0])
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--eval-seeds", type=int, nargs="+", default=[1, 2, 3])
    ap.add_argument("--near_frac", type=float, default=0.0)
    ap.add_argument("--far_frac", type=float, default=0.0)
    ap.add_argument("--combine", default="mean", choices=("mean", "median"))
    ap.add_argument("--ood", action="store_true",
                    help="also run goal 23's nine stress axes for the ensemble and print the gate")
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)
    policies = [load_policy(p) for p in args.checkpoints]
    names = [Path(p).stem.replace("best_actor", "").strip("_") or "incumbent" for p in args.checkpoints]
    report: dict = {"checkpoints": args.checkpoints, "base_lead": args.base_lead,
                    "combine": args.combine, "spins": {}, "totals": {}}
    totals = {name: 0.0 for name in names + ["ensemble"]}
    print(f"{'scenario':16s} " + " ".join(f"{n[:14]:>14s}" for n in names)
          + f" {'ensemble':>14s} {'E(base)':>10s} {'B':>8s}")
    for spin in args.spins:
        cfg = ChainVecCfg(spin_rad_s=(spin, spin), episode_seconds=args.steps / ChainVecCfg().control_hz,
                          base_lead=args.base_lead, near_frac=args.near_frac, far_frac=args.far_frac)
        row: dict = {}
        hits_row = {}
        spread_row: dict = {}
        for name, policy in zip(names, policies):
            runs = [rollout(cfg, ensemble_action_fn([policy], args.combine), args.num_envs, args.steps, s)
                    for s in args.eval_seeds]
            row[name] = float(np.mean([r["hit_rate"] for r in runs]))
            hits_row[name] = float(np.mean([r["hits"] for r in runs]))
            spread_row[name] = float(np.max([r["hits"] for r in runs])
                                     - np.min([r["hits"] for r in runs]))
            totals[name] += hits_row[name]
        runs = [rollout(cfg, ensemble_action_fn(policies, args.combine), args.num_envs, args.steps, s)
                for s in args.eval_seeds]
        row["ensemble"] = float(np.mean([r["hit_rate"] for r in runs]))
        hits_row["ensemble"] = float(np.mean([r["hits"] for r in runs]))
        spread_row["ensemble"] = float(np.max([r["hits"] for r in runs])
                                       - np.min([r["hits"] for r in runs]))
        totals["ensemble"] += hits_row["ensemble"]
        e_runs = [rollout(cfg, _straight, args.num_envs, args.steps, s, base_lead=None)
                  for s in args.eval_seeds]
        b_runs = [rollout(cfg, _ring_model, args.num_envs, args.steps, s, base_lead=False)
                  for s in args.eval_seeds]
        row["E_env_base"] = float(np.mean([r["hit_rate"] for r in e_runs]))
        row["B_ring"] = float(np.mean([r["hit_rate"] for r in b_runs]))
        report["spins"][f"spin_{spin:g}_rad_s"] = {"hit_rate": row, "hits_per_episode": hits_row,
                                                   "hits_spread": spread_row}
        print(f"{f'spin_{spin:g}':16s} "
              + " ".join(f"{row[n]:14.3f}" for n in names)
              + f" {row['ensemble']:14.3f} {row['E_env_base']:10.3f} {row['B_ring']:8.3f}")
    report["totals"] = totals
    print(f"{'TOTAL hits/ep':16s} " + " ".join(f"{totals[n]:14.2f}" for n in names)
          + f" {totals['ensemble']:14.2f}")
    if args.ood:
        import dataclasses

        from common.config import load_config

        base = ChainVecCfg(base_lead=args.base_lead, near_frac=args.near_frac, far_frac=args.far_frac)
        cases = {
            "in_distribution": {},
            "delay_90ms": {"min_latency_s": 0.090, "max_latency_s": 0.090},
            "delay_120ms": {"min_latency_s": 0.120, "max_latency_s": 0.120},
            "omega_22": {"spin_rad_s": (22.0, 22.0)},
            "omega_25": {"spin_rad_s": (25.0, 25.0)},
            "omega_30": {"spin_rad_s": (30.0, 30.0)},
            "depth_error_10pct": {"depth_sigma_frac": (0.10, 0.10)},
            "depth_error_15pct": {"depth_sigma_frac": (0.15, 0.15)},
            "near_0p8_1p2m": {"distance_m": (0.8, 1.2)},
            "far_8_12m": {"distance_m": (8.0, 12.0)},
        }
        sweep = {}
        fn = ensemble_action_fn(policies, args.combine)
        for case, overrides in cases.items():
            cfg = ChainVecCfg(**{**dataclasses.asdict(base), **overrides})
            runs = [rollout(cfg, fn, args.num_envs, args.steps, s) for s in args.eval_seeds]
            sweep[case] = {"hit_rate": float(np.mean([r["hit_rate"] for r in runs])),
                           "shots": float(np.mean([r["shots"] for r in runs]))}
        ref = sweep["in_distribution"]["hit_rate"]
        budget = float(load_config("curriculum")["progression"]["ood_degradation_budget"])
        report["ood"] = {"budget": budget, "cases": sweep}
        print(f"[ood] ensemble in-distribution {ref:.3f}, budget {budget:.0%}")
        for case, row in sweep.items():
            drop = 1.0 - row["hit_rate"] / ref if ref else float("nan")
            verdict = "ok" if drop <= budget else "OUT"
            print(f"      {case:20s} hit={row['hit_rate']:.3f} drop={drop * 100:5.1f}% {verdict}")
    out = Path(args.out) if args.out else (ROOT / "evaluation" / "reports" / "eval_ensemble.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(f"[ensemble] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
