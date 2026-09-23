"""Which evaluation protocol is the honest one?  Memoryless vs carried GRU hidden state.

final_comparison.py / compare_baselines.py (and the trainer's own scenario_sweep) call
policy.act(obs, critic, deterministic=True) with no hidden argument.  act then falls back to
initial_hidden on *every* step, so a *recurrent* policy is scored as a memoryless one -- while the
PPO rollout, the curriculum gate (train_recurrent_ppo.deterministic_hit_rate) and the exported ONNX
(policies/export.py) all carry the hidden state across steps.

This script runs both protocols through the identical environment (same cfg, seed, steps, same env
class) so the size of the harness error is *measured* instead of argued about.  --force-fire
additionally pins the trigger request to 1.0 (the environment's own gate still decides what leaves
the barrel), which separates "the aim is wrong" from "the trigger is too shy".

    python scripts/diag_memory_eval.py --checkpoints checkpoints/best_actor_v8_s7.pt
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import torch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv   # noqa: E402
from policies.networks import NetworkCfg, RecurrentActorCritic      # noqa: E402

sys.path.insert(0, str(ROOT / "scripts"))
from compare_baselines import _constant_velocity, _ring_model       # noqa: E402

def zero_delta_fn(env: ChainVecEnv):
    """Control policy: no correction at all, trigger held open.

    With --absolute_action the impact point is meas + delta, so delta = 0 means "aim exactly at the
    measured plate" -- for a stationary target that is the correct answer, and it is what the
    analytic baselines reduce to when the target does not move.  If the trained policy scores far
    below this control, the loss is the aim head's *offset*, not the trigger and not the plant.
    """

    action = torch.zeros(env.num_envs, 4)
    action[:, 3] = 1.0
    return action.numpy()


PROTOCOLS = ((False, False, "rl_memless"), (True, False, "rl_memory"),
             (False, True, "rl_memless_force_fire"), (True, True, "rl_memory_force_fire"))


def load_policy(path: str) -> RecurrentActorCritic:
    payload = torch.load(path, map_location="cpu", weights_only=False)
    policy = RecurrentActorCritic(NetworkCfg(**payload["network"]))
    policy.load_state_dict(payload["policy"])
    return policy.eval()


def run(env: ChainVecEnv, action_fn, steps: int) -> dict:
    env.reset()
    info: dict = {}
    for _ in range(steps):
        _, _, _, _, _, info = env.step(action_fn(env))
    return {"hit_rate": float(info["hit_rate"]), "shots": float(info["shots"]),
            "hits": float(info["hits"]), "aim_error_deg": float(info["aim_error_deg"])}


def rl_fn(policy: RecurrentActorCritic, carry_memory: bool, force_fire: bool, trace: dict):
    """The two harness styles, plus the option to hold the trigger request open."""

    state = {"hidden": None}

    def fn(env: ChainVecEnv):
        n = env.num_envs
        if state["hidden"] is None:
            state["hidden"] = policy.initial_hidden(n)
        obs = torch.as_tensor(env._obs(), dtype=torch.float32)
        critic = torch.as_tensor(env._critic_obs(obs), dtype=torch.float32)
        with torch.no_grad():
            action, _, _, hidden = policy.act(obs, critic, state["hidden"], deterministic=True)
        if force_fire:
            action = action.clone()
            action[:, 3] = 1.0
        trace["delta_abs"] += float(action[:, :3].abs().mean())
        trace["delta_axis"] += action[:, :3].mean(dim=0)
        trace["steps"] += 1
        done = (env.step_count >= env.cfg.episode_steps).float()
        keep = (1.0 - done).reshape(1, -1, 1)
        # carry the memory (as training, the curriculum gate and the ONNX export do), or throw it
        # away every step (what the published comparison currently does)
        state["hidden"] = ((hidden[0] * keep, hidden[1] * keep) if carry_memory
                           else policy.initial_hidden(n))
        return action.numpy()

    return fn


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoints", nargs="+", required=True)
    ap.add_argument("--spins", type=float, nargs="+", default=[0.0, 5.0, 10.0, 20.0])
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--eval-seed", type=int, default=1)
    ap.add_argument("--force-fire", action="store_true",
                    help="also evaluate with the trigger request pinned to 1.0")
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports"
                                        / "memory_eval_diag.json"))
    args = ap.parse_args(argv)

    policies = [(Path(p).stem, load_policy(p)) for p in args.checkpoints]
    rows: list[dict] = []
    header = (f"{'checkpoint':18s} {'spin':>5s} {'A:CV':>6s} {'B:ring':>6s} {'zero':>6s} "
              f"{'RL memless':>11s} {'RL memory':>10s}")
    if args.force_fire:
        header += f" {'ml+fire':>8s} {'mem+fire':>9s}"
    print(header)
    for spin in args.spins:
        cfg = ChainVecCfg(spin_rad_s=(spin, spin),
                          episode_seconds=args.steps / ChainVecCfg().control_hz)
        row: dict = {"spin": spin}
        for label, fn in (("baseline_A", _constant_velocity), ("baseline_B", _ring_model),
                          ("baseline_zero", zero_delta_fn)):
            env = ChainVecEnv(num_envs=args.num_envs, cfg=cfg, seed=args.eval_seed, device="cpu")
            row[label] = run(env, fn, args.steps)
        for name, policy in policies:
            for carry, fire, key in PROTOCOLS:
                if fire and not args.force_fire:
                    continue
                trace = {"delta_abs": 0.0, "delta_axis": torch.zeros(3), "steps": 0}
                env = ChainVecEnv(num_envs=args.num_envs, cfg=cfg, seed=args.eval_seed, device="cpu")
                result = run(env, rl_fn(policy, carry, fire, trace), args.steps)
                result["mean_abs_delta_m"] = trace["delta_abs"] / max(trace["steps"], 1)
                result["mean_delta_xyz_m"] = [float(v) for v in
                                              trace["delta_axis"] / max(trace["steps"], 1)]
                row.setdefault(name, {})[key] = result
        first = policies[0][0]
        line = (f"{first:18s} {spin:5.0f} {row['baseline_A']['hit_rate']:6.3f} "
                f"{row['baseline_B']['hit_rate']:6.3f} {row['baseline_zero']['hit_rate']:6.3f} "
                f"{row[first]['rl_memless']['hit_rate']:11.3f} "
                f"{row[first]['rl_memory']['hit_rate']:10.3f}")
        if args.force_fire:
            line += (f" {row[first]['rl_memless_force_fire']['hit_rate']:8.3f}"
                     f" {row[first]['rl_memory_force_fire']['hit_rate']:9.3f}")
        print(line)
        rows.append(row)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"num_envs": args.num_envs, "steps": args.steps,
                               "eval_seed": args.eval_seed, "rows": rows}, indent=2),
                   encoding="utf8")
    print(f"[diag] wrote {out}")
    for name, _ in policies:
        cell = rows[0][name]
        print(f"[diag] {name} spin{rows[0]['spin']:.0f}: mean |delta| memless "
              f"{cell['rl_memless']['mean_abs_delta_m']:.3f} m, memory "
              f"{cell['rl_memory']['mean_abs_delta_m']:.3f} m")
        for key in ("rl_memless", "rl_memory"):
            axis = cell[key]["mean_delta_xyz_m"]
            print(f"[diag]   {key}: mean delta = ({axis[0]:+.3f}, {axis[1]:+.3f}, "+
                  f"{axis[2]:+.3f}) m")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
