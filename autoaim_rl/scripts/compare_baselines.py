"""Baseline vs RL on the same scenarios (project goal §19).

    python scripts/compare_baselines.py --checkpoint checkpoints/best_actor_v2.pt

Baseline A = constant-velocity lead, Baseline B = causal ring-centre/rotation estimator, RL = the
recurrent policy.  All three are driven through the *same* observation -> ballistic -> PID path in
the same environment, and scored by the same reward, so the table is apples to apples.

Known limitation of Baseline B (recorded, not hidden): with a plate-identity switch every ~5 frames
at 10 rad/s, a nearest-neighbour association resets often and the estimate collapses towards
Baseline A.  A full tracker needs the rotation model to associate across switches -- that is the
"切板" problem the reference implementation solves with its EKF.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
from pathlib import Path
import sys

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from evaluation.baselines import ConstantVelocityPolicy, RingEkfPolicy   # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv      # noqa: E402
from policies.networks import NetworkCfg, RecurrentActorCritic          # noqa: E402


def _run_env(env: ChainVecEnv, step_fn, steps: int = 200) -> dict:
    env.reset()
    info = {}
    for _ in range(steps):
        action = step_fn(env)
        _, _, _, _, _, info = env.step(action)
    return info


def _constant_velocity(env: ChainVecEnv):
    """Baseline A driven from the environment's own measurement history (vectorised per env)."""

    if not hasattr(env, "_cv_hist"):
        env._cv_hist = []
    env._cv_hist.append((env.meas[:, :3].clone(), env.t.clone()))
    env._cv_hist = env._cv_hist[-4:]
    delta = torch.zeros_like(env.meas[:, :3])
    if len(env._cv_hist) >= 2:
        p0, t0 = env._cv_hist[0]          # appended as (positions, time)
        p1, t1 = env._cv_hist[-1]
        dt = (t1 - t0).clamp_min(1e-6)[:, None]
        velocity = (p1 - p0) / dt
        rng = (env.meas[:, :3] - env._muzzle()).norm(dim=-1, keepdim=True)
        delta = velocity * (rng / env.bullet_speed[:, None])
    action = torch.zeros(env.num_envs, 4, device=env.device)
    action[:, :3] = delta.clamp(-env.cfg.max_hit_correction_m, env.cfg.max_hit_correction_m)
    # request the trigger continuously, exactly like a policy that always wants to shoot: the
    # environment's gate (fresh measurement + aim error + cooldown) decides what actually leaves the
    # barrel.  Asking only on the rare frame that carried a fresh measurement starved the baselines
    # to zero shots and made the comparison meaningless.
    action[:, 3] = 1.0
    return action.cpu().numpy()


def _ring_model(env: ChainVecEnv):
    """Baseline B: per-env scalar estimator driven by the measured plate position."""

    if not hasattr(env, "_ring_est"):
        env._ring_est = [RingEkfPolicy(ring_radius_m=env.cfg.ring_radius_m) for _ in range(env.num_envs)]
        env._ring_last_valid = np.zeros(env.num_envs, np.float64)
    delta = np.zeros((env.num_envs, 3), np.float32)
    meas = env.meas.detach().cpu().numpy()
    valid = env.meas_valid.detach().cpu().numpy()
    speed = env.bullet_speed.detach().cpu().numpy()
    t = float(env.t[0])
    muzzle = np.array([0.0, 0.0, env.cfg.plate_height_m])
    for i in range(env.num_envs):
        if not valid[i]:
            # a missing frame is not a reason to throw the estimate away -- the tracker coasts on
            # its rotation model and only re-initialises after a real gap.  Resetting on every
            # empty frame (the first version of this harness did exactly that) left the estimator
            # with 0-1 samples for ever, which is why Baseline B looked identical to Baseline A.
            if t - env._ring_last_valid[i] > 0.5:
                env._ring_est[i].reset()
            continue
        env._ring_last_valid[i] = t
        rng = float(np.linalg.norm(meas[i, :3] - muzzle))
        delta[i] = env._ring_est[i](meas[i, :3], t, rng / max(float(speed[i]), 1e-3))
    action = np.zeros((env.num_envs, 4), np.float32)
    action[:, :3] = np.clip(delta, -env.cfg.max_hit_correction_m, env.cfg.max_hit_correction_m)
    action[:, 3] = 1.0
    return action


def _straight(env: ChainVecEnv):
    """Δ=0 control: aim straight at the measured plate, no lead at all (fires whenever allowed).

    Same control the MuJoCo harness uses, so the two engines can be compared on one axis.  Run it
    with ``residual_on_analytic_lead=False`` -- otherwise the environment adds its own CV lead and
    this stops being a Δ=0 control.
    """

    action = np.zeros((env.num_envs, 4), np.float32)
    action[:, 3] = 1.0
    return action


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", default=str(ROOT / "checkpoints" / "best_actor_v2.pt"))
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--spins", type=float, nargs="+", default=[0.0, 5.0, 10.0, 15.0, 20.0])
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports" / "baselines.json"))
    ap.add_argument("--near_frac", type=float, default=0.0,
                    help="distance buckets of the training distribution; the eval bundle and "
                         "this table must use the same values or they measure different tasks")
    ap.add_argument("--far_frac", type=float, default=0.0)
    ap.add_argument("--base_lead", default="cv", choices=("cv", "ring", "ring_track", "none"),
                    help="analytic base the *policy* corrects; also used for the E baseline (the "
                         "environment's own lead with delta=0), so the RL's base can be compared "
                         "with baseline B's own tracker")
    args = ap.parse_args(argv)
    payload = torch.load(args.checkpoint, map_location="cpu", weights_only=False)
    policy = RecurrentActorCritic(NetworkCfg(**payload["network"]))
    policy.load_state_dict(payload["policy"])
    policy.eval()

    # The GRU hidden state is part of the policy (goal 4/26): carry it, and clear it for the envs
    # that just truncated.  Without this the recurrent policy is scored as a memoryless MLP while
    # the two baselines keep their own estimators -- not the "identical scenario" of goal 19.
    memory: dict[str, object] = {"hidden": None, "last_step": None}

    def rl_fn(env: ChainVecEnv):
        obs = torch.as_tensor(env._obs(), dtype=torch.float32)
        critic = torch.as_tensor(env._critic_obs(obs), dtype=torch.float32)
        if memory["hidden"] is None:
            memory["hidden"] = policy.initial_hidden(obs.shape[0], obs.device)
        steps = env.step_count.detach().cpu()
        masks = None
        if memory["last_step"] is not None:
            masks = 1.0 - (steps < memory["last_step"]).to(torch.float32)
        memory["last_step"] = steps
        with torch.no_grad():
            action, _, _, hidden = policy.act(obs, critic, memory["hidden"], masks,
                                              deterministic=True)
        memory["hidden"] = hidden
        return action.numpy()

    results: dict[str, dict] = {}
    for spin in args.spins:
        cfg = ChainVecCfg(spin_rad_s=(spin, spin),
                          episode_seconds=args.steps / ChainVecCfg().control_hz,
                          near_frac=args.near_frac, far_frac=args.far_frac,
                          base_lead=args.base_lead)
        key = f"spin_{spin:g}_rad_s"
        results[key] = {}
        for name, fn in (("baseline_A_constant_velocity", _constant_velocity),
                         ("baseline_B_ring_model", _ring_model),
                         ("baseline_Z_straight", _straight),
                         ("baseline_E_env_lead", _straight), ("rl_policy", rl_fn)):
            # The baselines compute the *whole* aim point themselves, so the environment must not
            # also add its analytic lead on top (the double lead handicapped A and B; the RL policy
            # is a residual and legitimately uses the environment's base).  Same seed => same
            # scenario, so the comparison stays apples-to-apples.
            # E keeps the environment's analytic lead ON (delta=0 on top of it): that is the base the
            # RL actor actually corrects, so it is the right reference for "is the RL better than what
            # it was given".
            env_cfg = (cfg if name in ("rl_policy", "baseline_E_env_lead")
                       else dataclasses.replace(cfg, residual_on_analytic_lead=False))
            env = ChainVecEnv(num_envs=args.num_envs, cfg=env_cfg, seed=7, device="cpu")
            info = _run_env(env, fn, steps=args.steps)
            results[key][name] = {"hit_rate": info["hit_rate"], "shots": info["shots"],
                                  "hits": info["hits"]}
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"checkpoint": args.checkpoint,
                              "scored_with": {"base_lead": args.base_lead,
                                              "near_frac": args.near_frac,
                                              "far_frac": args.far_frac},
                              "scenarios": results}, indent=2) + "\n", encoding="utf8")
    header = (f"{'scenario':16s} {'A: CV':>10s} {'B: ring':>10s} {'Z: straight':>12s} "
              f"{'E: env base':>12s} {'RL':>10s}")
    print(header)
    for key, values in results.items():
        print(f"{key:16s} {values['baseline_A_constant_velocity']['hit_rate']:10.3f} "
               f"{values['baseline_B_ring_model']['hit_rate']:10.3f} "
               f"{values['baseline_Z_straight']['hit_rate']:12.3f} "
               f"{values['baseline_E_env_lead']['hit_rate']:12.3f} "
               f"{values['rl_policy']['hit_rate']:10.3f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
