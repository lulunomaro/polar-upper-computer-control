"""Multi-seed baseline vs RL table (goal §19), with the seed spread made explicit.

    python scripts/final_comparison.py --checkpoints checkpoints/best_actor_v8_s7.pt checkpoints/best_actor_v8_s11.pt

Single runs of this task differ by up to 0.19 hit rate between seeds (measured on v2 vs v6, same
recipe), so a one-number claim is not evidence.  This reports mean and spread over the given
checkpoints plus the two analytic baselines, all through the identical protocol.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
from pathlib import Path
import sys

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv   # noqa: E402
from policies.networks import NetworkCfg, RecurrentActorCritic      # noqa: E402

sys.path.insert(0, str(ROOT / "scripts"))
from compare_baselines import _constant_velocity, _ring_model       # noqa: E402


def rl_action_fn(policy: RecurrentActorCritic, memory: bool = True):
    """Roll the *recurrent* policy the way it is trained (goal 4/26: the GRU hidden state is state).

    The first version of this harness called ``act(obs, critic)`` without a hidden state, which made
    ``forward`` fall back to ``initial_hidden`` -- i.e. the GRU was zeroed at *every* step and the
    policy was scored as a memoryless MLP while baseline B kept its own filter.  That is not the
    "identical scenario" the goal asks for, so memory is threaded by default and the old behaviour
    is kept behind ``--no_memory`` as an explicit ablation.
    """

    state: dict[str, object] = {"hidden": None, "last_step": None}

    def fn(env: ChainVecEnv):
        obs = torch.as_tensor(env._obs(), dtype=torch.float32)
        critic = torch.as_tensor(env._critic_obs(obs), dtype=torch.float32)
        hidden = None
        masks = None
        if memory:
            if state["hidden"] is None:
                state["hidden"] = policy.initial_hidden(obs.shape[0], obs.device)
            steps = env.step_count.detach().cpu()
            last = state["last_step"]
            if last is not None:
                # an env whose counter went backwards just hit truncation and must forget
                masks = 1.0 - (steps < last).to(torch.float32)
            state["last_step"] = steps
            hidden = state["hidden"]
        with torch.no_grad():
            action, _, _, new_hidden = policy.act(obs, critic, hidden, masks, deterministic=True)
        if memory:
            state["hidden"] = new_hidden
        return action.numpy()

    return fn


def run(cfg: ChainVecCfg, fn, num_envs: int, steps: int, seed: int,
        base_lead: bool | None = None) -> dict:
    """``base_lead=False`` turns the environment's analytic lead off: the baselines build the whole
    aim point themselves and must not have it added twice (goal 19 "identical scenario")."""

    if base_lead is not None:
        cfg = dataclasses.replace(cfg, residual_on_analytic_lead=base_lead)
    env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
    env.reset()
    info = {}
    for _ in range(steps):
        _, _, _, _, _, info = env.step(fn(env))
    return {"hit_rate": info["hit_rate"], "shots": info["shots"], "hits": info["hits"]}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoints", nargs="+", required=True)
    ap.add_argument("--spins", type=float, nargs="+", default=[0.0, 5.0, 10.0, 15.0, 20.0])
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--eval-seeds", type=int, nargs="+", default=[1, 2, 3])
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports"
                                        / "final_comparison.json"))
    ap.add_argument("--no_memory", action="store_true",
                    help="ablation: zero the GRU hidden state every step (the old, biased harness)")
    args = ap.parse_args(argv)
    policies = []
    for path in args.checkpoints:
        payload = torch.load(path, map_location="cpu", weights_only=False)
        policy = RecurrentActorCritic(NetworkCfg(**payload["network"]))
        policy.load_state_dict(payload["policy"])
        policies.append(policy.eval())
    table: dict[str, dict] = {}
    for spin in args.spins:
        cfg = ChainVecCfg(spin_rad_s=(spin, spin),
                          episode_seconds=args.steps / ChainVecCfg().control_hz)
        key = f"spin_{spin:g}_rad_s"
        row: dict[str, dict] = {}
        for name, fn in (("baseline_A_constant_velocity", _constant_velocity),
                         ("baseline_B_ring_model", _ring_model)):
            runs = [run(cfg, fn, args.num_envs, args.steps, s, base_lead=False)
                    for s in args.eval_seeds]
            row[name] = {"mean": float(np.mean([r["hit_rate"] for r in runs])),
                         "spread": float(np.max([r["hit_rate"] for r in runs])
                                         - np.min([r["hit_rate"] for r in runs]))}
        for i, policy in enumerate(policies):
            fn = rl_action_fn(policy, memory=not args.no_memory)
            runs = [run(cfg, fn, args.num_envs, args.steps, s) for s in args.eval_seeds]
            rates = [r["hit_rate"] for r in runs]
            row[f"rl_policy_{i}"] = {"mean": float(np.mean(rates)),
                                     "spread": float(np.max(rates) - np.min(rates)),
                                     "checkpoint": args.checkpoints[i]}
        all_rl = [row[k]["mean"] for k in row if k.startswith("rl_policy")]
        row["rl_policy_mean"] = {"mean": float(np.mean(all_rl)),
                                 "spread": float(np.max(all_rl) - np.min(all_rl))}
        table[key] = row
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"checkpoints": [str(c) for c in args.checkpoints],
                               "scored_with": {"num_envs": args.num_envs,
                                               "steps": args.steps,
                                               "spins": list(args.spins),
                                               "memory": not args.no_memory},
                               "evaluation_seeds": args.eval_seeds,
                               "scenarios": table}, indent=2)
                   + "\n", encoding="utf8")
    print(f"{'scenario':16s} {'A: CV':>10s} {'B: ring':>10s} {'RL mean':>10s} {'RL spread':>10s}")
    for key, row in table.items():
        print(f"{key:16s} {row['baseline_A_constant_velocity']['mean']:10.3f} "
              f"{row['baseline_B_ring_model']['mean']:10.3f} "
              f"{row['rl_policy_mean']['mean']:10.3f} {row['rl_policy_mean']['spread']:10.3f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
