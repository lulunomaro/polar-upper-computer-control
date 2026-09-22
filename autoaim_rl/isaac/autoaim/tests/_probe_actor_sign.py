"""Scratch: after a short PPO run, does the actor aim towards or away from the lead point?"""

import sys
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from isaaclab_rl.rsl_rl import (  # noqa: E402
    RslRlOnPolicyRunnerCfg, RslRlPpoActorCriticCfg, RslRlPpoAlgorithmCfg,
    handle_deprecated_rsl_rl_cfg)
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from autoaim_vec import DrCfg  # noqa: E402
from autoaim_vecenv import AutoAimVecEnv  # noqa: E402
from importlib import metadata  # noqa: E402


def lead_action(obs, core, k=2.0, tol=0.02):
    dim = core.plate_feature_dim
    feats = obs[:, 7:7 + dim * core.n_armor].reshape(-1, core.n_armor, dim)
    vis = feats[..., 0] > 0.5
    cost = torch.where(vis, feats[..., 8].abs() + feats[..., 9].abs(),
                       torch.full_like(feats[..., 0], 1e6))
    best = cost.argmin(dim=-1)[:, None]
    return feats[..., 8].gather(1, best).squeeze(1), feats[..., 9].gather(1, best).squeeze(1)


def main() -> None:
    torch.manual_seed(0)
    dr = DrCfg(enabled=False)
    env = AutoAimVecEnv(num_envs=1024, device="cpu", dr=dr, seed=1, reward_scale=0.1)
    cfg = RslRlOnPolicyRunnerCfg(
        seed=0, device="cpu", num_steps_per_env=24, max_iterations=60,
        obs_groups={"actor": ["policy"], "critic": ["policy"]}, save_interval=1000,
        experiment_name="probe", run_name="probe",
        policy=RslRlPpoActorCriticCfg(init_noise_std=0.15, actor_hidden_dims=[256, 128, 64],
                                      critic_hidden_dims=[256, 128, 64], activation="elu"),
        algorithm=RslRlPpoAlgorithmCfg(entropy_coef=0.0005, learning_rate=1e-4,
                                       num_learning_epochs=5, num_mini_batches=4),
    )
    runner = OnPolicyRunner(env, handle_deprecated_rsl_rl_cfg(cfg, metadata.version("rsl-rl-lib")).to_dict(),
                            log_dir=None, device="cpu")
    actor = runner.alg.actor
    for label in ("before", "after"):
        if label == "after":
            runner.learn(num_learning_iterations=60, init_at_random_ep_len=True)
        env.core.spin_scale = 0.0
        env.reset()
        az_list, act_list, err_list = [], [], []
        with torch.inference_mode():
            for _ in range(200):
                td = env.get_observations()
                a = actor(td).clamp(-1, 1)
                az, el = lead_action(td["policy"], env.core)
                env.step(a)
                az_list.append(az)
                act_list.append(a[:, 0])
                err_list.append(torch.rad2deg(env.core.aim_error_rad()))
        az = torch.cat(az_list)
        act = torch.cat(act_list)
        err = torch.cat(err_list)
        corr = float(torch.corrcoef(torch.stack((az, act)))[0, 1])
        print(f"[{label}] corr(lead_az, yaw_action)={corr:+.3f} mean|yaw|={float(act.abs().mean()):.3f} "
              f"mean aim err={float(err.mean()):.2f} deg")


if __name__ == "__main__":
    main()
