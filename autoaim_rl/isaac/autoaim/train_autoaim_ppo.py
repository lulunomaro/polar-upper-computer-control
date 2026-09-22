r"""PPO training entry point for the RM auto-aim task (see autoaim_env.py / autoaim_vec.py).

Examples (run from the repo root, RTX 3060 12 GB):

  # contract smoke: 64 envs, 200 env steps, prints the live shapes and stats
  .venv-isaaclab\Scripts\python.exe isaac\autoaim\train_autoaim_ppo.py --num_envs 64 --dry_run 200 --headless

  # short training smoke: 256 envs, 5 iterations
  .venv-isaaclab\Scripts\python.exe isaac\autoaim\train_autoaim_ppo.py --num_envs 256 --max_iterations 5 --headless

  # real run (4096 envs is the throughput sweet spot, 6 s episodes, spin curriculum 0.5 -> 1.0)
  .venv-isaaclab\Scripts\python.exe isaac\autoaim\train_autoaim_ppo.py --num_envs 4096 ^
      --max_iterations 1500 --run_name autoaim_v1 --headless
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path

THIS = Path(__file__).resolve().parent
REPO = THIS.parents[1]
sys.path.insert(0, str(THIS))

parser = argparse.ArgumentParser(description="RM auto-aim Isaac Lab PPO")
parser.add_argument("--num_envs", type=int, default=2048)
parser.add_argument("--max_iterations", type=int, default=500)
parser.add_argument("--steps_per_env", type=int, default=24)
parser.add_argument("--learning_rate", type=float, default=1.0e-4)
parser.add_argument("--init_std", type=float, default=None,
                    help="action noise std; RM_INIT_STD overrides. 0.05 default -- see the note in "
                         "runner_config(): the aim margin is ~0.0135 rad (0.77 deg at 5 m) while a "
                         "std of 0.5 on the rate command is +-5 rad/s of jitter, i.e. the sampled "
                         "rollouts can never hit, which is exactly how the first run died.")
parser.add_argument("--entropy_coef", type=float, default=0.0005,
                    help="default lowered from 0.005: this rsl_rl has no std_range clamp, so the "
                         "entropy bonus walks the learnable std up until aiming is impossible")
parser.add_argument("--save_interval", type=int, default=50)
parser.add_argument("--run_name", type=str, default="autoaim_v1")
parser.add_argument("--seed", type=int, default=42)
parser.add_argument("--log_root", type=str, default=str(REPO / "logs" / "isaac_autoaim"))
parser.add_argument("--report", type=str, default="")
parser.add_argument("--episode_seconds", type=float, default=6.0)
parser.add_argument("--hits_to_kill", type=int, default=0)
parser.add_argument("--spin_scale", type=float, default=1.0,
                    help="target spin-rate multiplier (0.5 = half speed); see --curriculum_iters")
parser.add_argument("--reward_scale", type=float, default=0.05,
                    help="multiply every reward (O(1) returns keep the critic fittable)")
parser.add_argument("--curriculum_iters", type=int, default=0,
                    help="ramp spin_scale -> 1.0 over this many iterations (0 = use --spin_scale as-is)")
parser.add_argument("--init_checkpoint", type=str, default="")
parser.add_argument("--init_actor", type=str, default="",
                    help="actor weights from train_autoaim_bc.py (teacher distillation warm start); "
                         "without it PPO drifts on this task -- see the note in runner_config()")
parser.add_argument("--actor_std", type=float, default=None,
                    help="exploration std after a warm start (0.02-0.03 recommended)")
parser.add_argument("--fire_std", type=float, default=None,
                    help="exploration std for the trigger channel only.  A warm-started trigger is "
                         "conservative; point-blank firing windows are ~50 ms, and with std 0.02 PPO "
                         "never explores 'fire more' -- measured: 7.7 vs 13.9 hits per episode")
parser.add_argument("--freeze_actor_iters", type=int, default=0,
                    help="let the randomly initialised critic catch up before touching the actor")
parser.add_argument("--no_dr", action="store_true",
                    help="disable the measured real-robot DR ranges (debug only)")
parser.add_argument("--obs_history", type=int, default=1,
                    help="stack the last K observations (5 = best measured: 39.5%% vs 36.3%% hits)")
parser.add_argument("--residual_aim", action="store_true",
                    help="analytic fire control + policy correction (best measured: 43.0%% hits)")
parser.add_argument("--zero_rate_head", action="store_true",
                    help="with --residual_aim/--init_actor: zero the yaw/pitch output rows so the "
                         "residual starts at exactly 0 (otherwise the base law is applied twice)")
parser.add_argument("--normalize_adv", dest="normalize_adv", action="store_true", default=True,
                    help="standardise advantages per minibatch (rsl_rl defaults to False, which "
                         "with Adam makes a tiny noisy advantage a full-size parameter step)")
parser.add_argument("--no_normalize_adv", dest="normalize_adv", action="store_false")
parser.add_argument("--dry_run", type=int, default=0, help="run this many env steps with zero actions and exit")

from isaaclab.app import AppLauncher  # noqa: E402

AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
RM_INIT_STD = float(os.environ.get("RM_INIT_STD", "0.05"))
if args.init_std is not None:      # CLI wins over the environment variable
    RM_INIT_STD = float(args.init_std)
launcher = AppLauncher(args)
app = launcher.app

from importlib import metadata  # noqa: E402

import torch  # noqa: E402
from isaaclab_rl.rsl_rl import (  # noqa: E402
    RslRlOnPolicyRunnerCfg, RslRlPpoActorCriticCfg, RslRlPpoAlgorithmCfg,
    RslRlVecEnvWrapper, handle_deprecated_rsl_rl_cfg)
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from autoaim_env import AutoAimEnv, AutoAimEnvCfg  # noqa: E402


def build_env() -> AutoAimEnv:
    cfg = AutoAimEnvCfg()
    cfg.scene.num_envs = args.num_envs
    cfg.seed = args.seed
    cfg.episode_length_s = args.episode_seconds
    cfg.hits_to_kill = args.hits_to_kill
    cfg.spin_scale = args.spin_scale
    cfg.reward_scale = args.reward_scale
    cfg.dr_enabled = not args.no_dr
    cfg.obs_history = args.obs_history
    cfg.residual_aim = args.residual_aim
    cfg.sim.device = args.device
    return AutoAimEnv(cfg=cfg)


def runner_config() -> RslRlOnPolicyRunnerCfg:
    return RslRlOnPolicyRunnerCfg(
        seed=args.seed,
        device=args.device,
        num_steps_per_env=args.steps_per_env,
        max_iterations=args.max_iterations,
        obs_groups={"actor": ["policy"], "critic": ["policy"]},  # only a policy group exists
        save_interval=args.save_interval,
        experiment_name="isaac_autoaim",
        run_name=args.run_name,
        clip_actions=1.0,          # the core clips the rate commands to [-1, 1] anyway
        check_for_nan=True,
        policy=RslRlPpoActorCriticCfg(
            init_noise_std=RM_INIT_STD, actor_hidden_dims=[256, 128, 64],
            critic_hidden_dims=[256, 128, 64], activation="elu"),
        algorithm=RslRlPpoAlgorithmCfg(
            value_loss_coef=1.0, use_clipped_value_loss=True, clip_param=0.2,
            entropy_coef=args.entropy_coef, num_learning_epochs=5, num_mini_batches=4,
            normalize_advantage_per_mini_batch=args.normalize_adv,
            learning_rate=args.learning_rate, schedule="fixed", gamma=0.99,
            lam=0.95, desired_kl=0.01, max_grad_norm=1.0),
    )


def dry_run(env: AutoAimEnv, steps: int) -> dict:
    """Zero-action rollout: proves the env steps and reports the live auto-aim statistics."""

    env.reset()
    zeros = torch.zeros(env.num_envs, env.cfg.action_space, device=env.device)
    reward_sum = 0.0
    start = time.perf_counter()
    info = {}
    for _ in range(steps):
        _, reward, _, _, extras = env.step(zeros)
        reward_sum += float(reward.mean().item())
        info = dict(extras.get("log", {}))
    wall = time.perf_counter() - start
    return {
        "steps": steps,
        "wall_s": wall,
        "control_steps_per_s": steps / max(wall, 1e-9),
        "env_steps_per_s": steps * env.num_envs / max(wall, 1e-9),
        "mean_reward_per_step": reward_sum / max(1, steps),
        "mean_episode_len_steps": float(env.episode_length_buf.float().mean().item()),
        "log": {k: float(v) for k, v in info.items()},
    }


def spin_schedule() -> list[tuple[int, float]]:
    """(iterations, spin_scale) segments -- ``runner.learn`` is called once per segment."""

    if args.curriculum_iters <= 0:
        return [(args.max_iterations, args.spin_scale)]
    chunks, done, out = 10, 0, []
    step = max(1, args.curriculum_iters // chunks)
    for i in range(chunks):
        n = step if i < chunks - 1 else max(1, args.curriculum_iters - done)
        done += n
        out.append((n, args.spin_scale + (1.0 - args.spin_scale) * (i + 1) / chunks))
    if args.max_iterations - done > 0:
        out.append((args.max_iterations - done, 1.0))
    return out


def main() -> None:
    env = build_env()
    info = env.describe()
    info.update({"mode": "dry_run" if args.dry_run else "train",
                 "episode_seconds": args.episode_seconds, "hits_to_kill": args.hits_to_kill})
    print("[autoaim] env: " + json.dumps(info, indent=2), flush=True)
    if args.dry_run:
        result = dry_run(env, args.dry_run)
        print("[autoaim] dry run: " + json.dumps(result, indent=2), flush=True)
        info["dry_run"] = result
        if args.report:
            Path(args.report).write_text(json.dumps(info, indent=2), encoding="utf8")
        env.close()
        return
    log_dir = os.path.join(args.log_root,
                           datetime.now().strftime("%Y-%m-%d_%H-%M-%S") + "_" + args.run_name)
    os.makedirs(log_dir, exist_ok=True)
    cfg = runner_config()
    vec_env = RslRlVecEnvWrapper(env, clip_actions=cfg.clip_actions)
    cfg = handle_deprecated_rsl_rl_cfg(cfg, metadata.version("rsl-rl-lib"))
    runner = OnPolicyRunner(vec_env, cfg.to_dict(), log_dir=log_dir, device=cfg.device)
    if args.init_checkpoint:
        runner.load(args.init_checkpoint)
        print("[autoaim] warm start from " + args.init_checkpoint, flush=True)
    if args.init_actor:
        ck = torch.load(args.init_actor, map_location=args.device, weights_only=False)
        sd = ck["actor"] if "actor" in ck else ck["actor_state_dict"]
        key = "mlp.0.weight"
        expect = int(env.core.obs_dim) * args.obs_history
        if key in sd and sd[key].shape[1] != expect:
            # zero-extend the 50-D BC warm start into the stacked input (newest frame last)
            w = sd[key]
            grown = torch.zeros(w.shape[0], expect, dtype=w.dtype, device=w.device)
            grown[:, expect - w.shape[1]:] = w
            sd[key] = grown
            print(f"[autoaim] expanded {key} {tuple(w.shape)} -> {tuple(grown.shape)}", flush=True)
        if args.zero_rate_head:
            out_w, out_b = "mlp.6.weight", "mlp.6.bias"
            if out_w in sd and out_b in sd:
                sd[out_w] = sd[out_w].clone()
                sd[out_b] = sd[out_b].clone()
                sd[out_w][:2, :] = 0.0
                sd[out_b][:2] = 0.0
                print("[autoaim] zeroed the yaw/pitch output rows (pure residual start)", flush=True)
        runner.alg.actor.load_state_dict(sd)
        print("[autoaim] actor warm start from " + args.init_actor, flush=True)
    if args.actor_std is not None:
        dist = runner.alg.actor.distribution
        if hasattr(dist, "std_param"):
            dist.std_param.data.fill_(float(args.actor_std))
        elif hasattr(dist, "log_std_param"):
            dist.log_std_param.data.fill_(float(torch.log(torch.tensor(args.actor_std))))
        print(f"[autoaim] exploration std forced to {args.actor_std}", flush=True)
    if args.fire_std is not None:
        dist = runner.alg.actor.distribution
        if hasattr(dist, "std_param"):
            dist.std_param.data[2] = float(args.fire_std)
        elif hasattr(dist, "log_std_param"):
            dist.log_std_param.data[2] = float(torch.log(torch.tensor(args.fire_std)))
        print(f"[autoaim] trigger exploration std forced to {args.fire_std}", flush=True)
    manifest = {
        "run_name": args.run_name, "num_envs": args.num_envs, "args": vars(args),
        "spin_schedule": spin_schedule(),
        "src_sha256_12": {
            name: __import__("hashlib").sha256((THIS / name).read_bytes()).hexdigest()[:12]
            for name in ("autoaim_core.py", "autoaim_vec.py", "autoaim_env.py", "train_autoaim_ppo.py")
        },
        "versions": {"torch": torch.__version__, "rsl_rl": metadata.version("rsl-rl-lib"),
                     "isaaclab": metadata.version("isaaclab")},
    }
    Path(log_dir, "run_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf8")
    print("[autoaim] log_dir=" + log_dir, flush=True)
    t0 = time.perf_counter()
    for n_iter, scale in spin_schedule():
        if n_iter <= 0:
            continue
        env.set_spin_scale(scale)
        print(f"[autoaim] spin_scale={scale:.3f} for {n_iter} iterations", flush=True)
        runner.learn(num_learning_iterations=n_iter, init_at_random_ep_len=True)
        log = {k: (float(v) if torch.is_tensor(v) else v) for k, v in
               (env.last_info or {}).items() if not torch.is_tensor(v) or v.numel() == 1}
        print("[autoaim] " + json.dumps(log, default=str), flush=True)
    wall = time.perf_counter() - t0
    info.update({"log_dir": log_dir, "wall_s": wall,
                 "iterations_per_s": args.max_iterations / max(wall, 1e-9)})
    print("[autoaim] training done: " + json.dumps(info, indent=2), flush=True)
    if args.report:
        Path(args.report).write_text(json.dumps(info, indent=2), encoding="utf8")
    env.close()


if __name__ == "__main__":
    import traceback

    try:
        main()
    except BaseException:
        crash = THIS / "train_autoaim_crash.txt"
        crash.write_text(traceback.format_exc(), encoding="utf8")
        print(traceback.format_exc(), flush=True)
        raise
    finally:
        app.close()
