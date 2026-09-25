"""Train the recurrent PPO policy on the vectorised chain (goal §17/§18).

    python scripts/train_recurrent_ppo.py --iterations 200 --num-envs 256

Writes ``checkpoints/best_actor.pt`` and ``evaluation/reports/rl_train.json``; the JSON contains
the per-scenario hit rate (stationary / 5 / 10 / 15 / 20 rad/s), because the goal is explicit that
an overall hit rate without the breakdown is meaningless (§18).
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import sys
import time
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.config import load_config                     # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv   # noqa: E402
from policies.networks import NetworkCfg, RecurrentActorCritic       # noqa: E402
from policies.ppo import PpoCfg, RecurrentPPO                        # noqa: E402


def curriculum_ladder() -> list[tuple[float, float]]:
    """(spin_max_rad_s, success_threshold) from ``configs/curriculum.yaml`` (goal §16).

    Progression is a *success* criterion, not a step count: the script advances when a short
    deterministic evaluation clears the stage's threshold.  A per-stage iteration cap exists only as
    a safety valve so one unreachable stage cannot consume the whole budget.
    """

    stages = load_config("curriculum")["target_stages"]
    ladder = []
    for name, values in stages.items():
        if values.get("motion") == "ood":
            continue
        ladder.append((float(values.get("spin_rad_s", 0.0)), float(values.get("threshold", 0.5))))
    return ladder or [(0.0, 0.9), (20.0, 0.6)]


def dr_ladder() -> list[float]:
    """DR strength per target stage (goal §13): ``DRx.scale`` from ``configs/curriculum.yaml``."""

    cfg = load_config("curriculum")
    stages = cfg["target_stages"]
    dr = cfg["dr_stages"]
    out: list[float] = []
    for _name, values in stages.items():
        if values.get("motion") == "ood":
            continue
        out.append(float(dr.get(values.get("dr_stage", "DR6"), {}).get("scale", 1.0)))
    return out or [1.0]


def should_advance_stage(gate: float, threshold: float, stage_iters: int,
                         stage_cap: int) -> tuple[bool, str]:
    """Goal §16's progression rule: advance on the *success* criterion, not on a step count.

    Returns ``(advance, reason)``.  ``stage_cap > 0`` keeps the historical safety valve (advance
    after that many iterations inside one stage, reason ``"valve"``), so a stage that turns out to be
    unreachable cannot eat the whole budget.  ``stage_cap <= 0`` disables the valve: the stage then
    only advances when the deterministic gate clears the threshold, which is the strict reading of
    "不要只使用固定训练步数作为升级标准".  Whatever the valve does, the reason travels into the log so
    a reader can tell a threshold-cleared stage from a forced one.
    """

    if gate >= threshold:
        return True, "gate"
    if stage_cap > 0 and stage_iters >= stage_cap:
        return True, "valve"
    return False, "hold"


def deterministic_hit_rate(ppo: RecurrentPPO, env: ChainVecEnv, steps: int = 50) -> float:
    """Short deterministic rollout used as the curriculum gate (not the training metric)."""

    obs, critic_obs = env.reset()
    hidden = ppo.policy.initial_hidden(env.num_envs, ppo.device)
    info = {}
    for _ in range(steps):
        obs_t = torch.as_tensor(obs, device=ppo.device, dtype=torch.float32)
        cobs_t = torch.as_tensor(critic_obs, device=ppo.device, dtype=torch.float32)
        with torch.no_grad():
            action, _, _, hidden = ppo.policy.act(obs_t, cobs_t, hidden, deterministic=True)
        obs, critic_obs, _, terminated, truncated, info = env.step(action.cpu().numpy())
        done = torch.as_tensor(terminated | truncated, device=ppo.device, dtype=torch.float32)
        hidden = ppo._masked_hidden(hidden, 1.0 - done)
    return float(info.get("hit_rate", 0.0))


def scenario_sweep(ppo: RecurrentPPO, spins=(0.0, 5.0, 10.0, 15.0, 20.0),
                   steps: int = 200, num_envs: int = 128, seed: int = 11,
                   base_lead: str = "cv") -> dict:
    """Per-scenario hit rate.  The GRU hidden state is threaded exactly like the training rollout
    (goal 4/26): an earlier version zeroed it every step, which scored a *memoryless* policy and
    disagreed with the curriculum gate, which did thread it."""

    out = {}
    for spin in spins:
        # the sweep must use the *training* base: a ring-trained actor scored on the CV base is
        # measured on a different task (the same class of mismatch found four times today)
        cfg = ChainVecCfg(spin_rad_s=(spin, spin), episode_seconds=steps / 100.0,
                          base_lead=base_lead)
        env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device=ppo.device)
        obs, critic = env.reset()
        hidden = ppo.policy.initial_hidden(env.num_envs, ppo.device)
        info = {}
        for _ in range(steps):
            obs_t = torch.as_tensor(obs, device=ppo.device, dtype=torch.float32)
            cobs_t = torch.as_tensor(critic, device=ppo.device, dtype=torch.float32)
            with torch.no_grad():
                action, _, _, hidden = ppo.policy.act(obs_t, cobs_t, hidden, deterministic=True)
            obs, critic, _, terminated, truncated, info = env.step(action.cpu().numpy())
            done = torch.as_tensor(terminated | truncated, device=ppo.device, dtype=torch.float32)
            hidden = ppo._masked_hidden(hidden, 1.0 - done)
        out[f"spin_{spin:g}_rad_s"] = {"hit_rate": info["hit_rate"], "shots": info["shots"],
                                       "hits": info["hits"], "aim_error_deg": info["aim_error_deg"]}
    return out


def analytic_base_hits(base_lead: str, spins=(0.0, 5.0, 10.0, 15.0, 20.0), steps: int = 200,
                       num_envs: int = 128, seed: int = 13, device: str = "cpu") -> float:
    """Total hits per episode of the Δ≡0 + always-fire reference on the same base (goal §19's E).

    Same construction `eval_checkpoint.py` uses for its ``E_env_base`` column: zero correction and the
    trigger held open, which leaves exactly the environment's analytic lead.  A run whose learned
    policy lands far below this number is not "a bit worse", it is broken -- the workstream has shipped
    three such runs (v38_s11's zero-shot MuJoCo fire, v43_s11 at 2.32 hits/episode and v44_s11 at
    8.41 against a 27.21 reference), and every one of them looked normal in the training reward.
    """

    total = 0.0
    for spin in spins:
        cfg = ChainVecCfg(spin_rad_s=(spin, spin), episode_seconds=steps / 100.0,
                          base_lead=base_lead)
        env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device=device)
        env.reset()
        action = np.zeros((num_envs, 4), np.float32)
        action[:, 3] = 1.0                     # fire whenever the gate allows
        info: dict = {}
        for _ in range(steps):
            _, _, _, _, _, info = env.step(action)
        total += float(info["hits"])
    return total


def collapse_suspected(policy_hits: float, base_hits: float, floor: float = 0.35) -> bool:
    """True when the policy keeps less than ``floor`` of the reference's hits per episode."""

    if not (base_hits > 0.0) or not torch.isfinite(torch.tensor(float(policy_hits))):
        return False
    return float(policy_hits) < float(floor) * float(base_hits)


def effective_learning_rate(args, rl) -> float:
    """The LR actually used: ``--learning_rate`` when given, else ``configs/rl.yaml``.

    C1b scales the batch by 8x and has to scale the step with it, so the learning rate needs a
    command-line override -- editing the shared yaml for one arm is how a recipe drifts without
    anyone noticing.  One helper so the trainer and the recorded recipe cannot disagree.
    """

    override = getattr(args, "learning_rate", None)
    return float(override if override is not None else rl["learning_rate"])
def build_recipe(env, args, rl) -> dict:
    """The run-defining configuration, recorded with every artefact (goal 15/36).

    Extracted from `main` so a test can check it against a constructed environment instead of
    paying for a training run.
    """

    return {
        "base_lead": str(args.base_lead),
        "near_frac": float(args.near_frac), "far_frac": float(args.far_frac),
        # The optimisation knobs belong in the recipe too: C1b is "2048 envs and scale the learning
        # rate with the batch", and a run whose LR cannot be read back cannot be attributed to a
        # batch size.  ``num_envs``/``iterations``/``seed`` are the rest of that same story.
        "num_envs": int(args.num_envs),
        "iterations": int(args.iterations),
        "seed": int(args.seed),
        "learning_rate": effective_learning_rate(args, rl),
        "epochs": int(rl["epochs"]),
        "entropy_coef": float(rl["entropy_coef"]),
        "value_loss_coef": float(rl["value_loss_coef"]),
        "max_grad_norm": float(rl["max_grad_norm"]),
        "damping_ratio_range": list(env.cfg.damping_ratio_range),
        "dropout_p": float(env.cfg.dropout_p), "dropout_p_max": float(env.cfg.dropout_p_max),
        "target_motion": str(env.cfg.target_motion),
        "target_heading_band_deg": float(env.cfg.target_heading_band_deg),
        "spin_rad_s": list(env.cfg.spin_rad_s),
        "spin_accel_max": float(env.cfg.spin_accel_max),
        "static_frac": float(env.cfg.static_frac),
        "two_plate_frac": float(env.cfg.two_plate_frac),
        "dr_extra": bool(env.cfg.dr_extra), "dr_scale": float(env.cfg.dr_scale),
        "motion_curriculum": bool(args.motion_curriculum),
        "jerk_penalty": float(env.cfg.jerk_penalty),
        "correction_penalty": float(env.cfg.correction_penalty),
        "aim_quality_weight": float(env.cfg.aim_quality_weight),
        "rollout_length": int(rl["rollout_length"]),
        "stage_threshold_scale": float(args.stage_threshold_scale),
        "stage_cap": int(args.stage_cap),
    }


def _pair(values) -> tuple[float, float]:
    """One or two floats -> a (lo, hi) range for the config (a single value is a degenerate range)."""

    if values is None:
        return (0.0, 0.0)
    vals = [float(v) for v in values]
    return (vals[0], vals[0]) if len(vals) == 1 else (vals[0], vals[1])


def _damping_range(values) -> tuple[float, float]:
    """One value pins zeta, two make a per-env range, none keeps the historical model (goal 12/21)."""

    if not values:
        return (1.0, 1.0)
    if len(values) == 1:
        return (float(values[0]), float(values[0]))
    return (float(values[0]), float(values[1]))


def measured_dropout_band() -> tuple[float, float]:
    """The measured PnP dropout band, from the one place that owns it (configs/domain_randomization.yaml).

    `perception.far_dropout_p` was moved from `assumed` to `measured` on 2026-09-24: the real archive had
    17.9 % of output ticks with no usable target (`evaluation/reports/DR_CALIBRATION_REAL_20260924.md`).
    The twin trainer never read that file, so every twin-line artefact -- including the delivered one -- was
    trained at a fixed 2 %, and the difference is measured at 16.6 % of hits per episode
    (`evaluation/reports/DROPOUT_SENSITIVITY_20260924.md`).  The Isaac line does read it.
    """

    band = load_config("domain_randomization")["perception"]["far_dropout_p"]
    return float(band.get("min", 0.0)), float(band.get("max", 0.0))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--iterations", type=int, default=200)
    ap.add_argument("--num-envs", type=int, default=256,
                    help="the twin is launch-bound: several hundred small kernels per step, so the "
                         "device crossover sits between 256 and 2048 envs (measured, see "
                         "scripts/bench_device_throughput.py).  Under it CPU is faster than CUDA.")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--learning_rate", type=float, default=None,
                    help="override configs/rl.yaml's learning rate.  C1b (2048 envs) has to scale the "
                         "step with the batch, and doing that by editing the shared yaml is how the "
                         "recipe drifts for every other run; the value used is recorded in the "
                         "artefact's recipe block")
    ap.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports" / "rl_train.json"))
    ap.add_argument("--checkpoint", default=str(ROOT / "checkpoints" / "best_actor.pt"))
    # ablation switches: reproduce the v2 recipe (absolute action, random aim head) exactly
    ap.add_argument("--absolute_action", action="store_true",
                    help="disable the analytic-lead base: the policy emits the whole hit point")
    ap.add_argument("--random_init_aim", action="store_true",
                    help="do not zero-init the aim head (v2 recipe)")
    ap.add_argument("--no_curriculum", action="store_true",
                    help="flat 0-20 rad/s spin range (old behaviour, for A/B)")
    ap.add_argument("--health_check", action=argparse.BooleanOptionalAction, default=True,
                    help="after training (default on, ~20 s), measure the Δ≡0 reference on the same "
                         "base and record whether the policy collapsed, in stdout and in the JSON")
    ap.add_argument("--abort_on_collapse", action="store_true",
                    help="with --health_check, exit 3 instead of 0 when the collapse flag fires, so a "
                         "queue can drop the seed instead of shipping a dead checkpoint")
    ap.add_argument("--stage_eval_every", type=int, default=20,
                    help="iterations between curriculum gate evaluations")
    ap.add_argument("--stage_eval_steps", type=int, default=50)
    ap.add_argument("--stage_cap", type=int, default=80,
                    help="safety valve: max iterations inside one stage; 0 disables the valve so a "
                         "stage can only advance on its success threshold (goal 16's 'no fixed step "
                         "count' rule, at the cost of a stage that may never clear)")
    ap.add_argument("--stage_threshold_scale", type=float, default=1.0,
                    help="scale the config's success thresholds; the published ladder (0.9/0.85/"
                         "0.8 ...) is unreachable inside a ~500-iteration budget, and with the "
                         "safety valve doing the advancing the policy is pushed on before it "
                         "consolidates (measured: v8 s7 0.259-0.381 vs v2's flat-range 0.316-0.469)")
    ap.add_argument("--base_lead", default="cv", choices=("cv", "ring", "ring_track", "none"),
                    help="analytic lead the actor corrects (goal 4).  'ring' is baseline B's "
                         "centre+rotation model, i.e. the strongest classical base, so the RL "
                         "residual is measured against the model it has to beat")
    ap.add_argument("--aim_shaping_weight", type=float, default=0.0,
                    help="dense reward on the commanded impact point (goal 14); 0 keeps the v9 "
                         "behaviour, ~0.05 gives the head a per-step gradient while hits dominate")
    ap.add_argument("--aim_shaping_tol", type=float, default=0.15,
                    help="distance (m) at which the aim-quality term reaches zero.  v11 used 0.15 "
                         "and the head still sat at |delta|~0.31 m: the reward is saturated inside "
                         "that plateau, so it cannot price a 0.2 m offset.  Keep it below the plate "
                         "half-width (0.0675 m) for the term to mean anything")
    ap.add_argument("--correction_penalty", type=float, default=0.0,
                    help="-w*|delta|^2, prices the hit-point correction (v2-v10 hand out ~0.2 m)")
    ap.add_argument("--max_correction", type=float, default=0.5,
                    help="hard cap on |delta| in metres (ChainVecCfg.max_hit_correction_m)")
    ap.add_argument("--dr_curriculum", action="store_true",
                    help="ramp the DR strength with the curriculum stage (goal 13: DR0 clean -> DR6 "
                         "compound strong).  Off by default so v2-v12 stay reproducible")
    ap.add_argument("--aim_warmup_iters", type=int, default=0,
                    help="mask the aim head's output for the first N iterations (policy fires with "
                         "no correction, so the trigger and the value function are learnt on top of "
                         "the analytic base), then re-zero the head and open it")
    ap.add_argument("--init_noise_std", type=float, default=None,
                    help="exploration std for the action (metres for the aim dims).  The default "
                         "0.3 m is 4x the plate half-width (0.0675 m), so most samples are noise; "
                         "v12 also showed that a cap below the std biases the whole update")
    ap.add_argument("--max_noise_std", type=float, default=None,
                    help="upper clamp for the learned std (defaults to NetworkCfg's 1.0)")
    ap.add_argument("--init_fire_logit", type=float, default=0.0,
                    help="bias the trigger at init; >0 = 'fire whenever the gate allows'.  Measured on "
                         "v21: that behaviour takes 4.3-4.7 hits/episode at 15-20 rad/s where the "
                         "learned timid trigger takes 0.4-0.8, so the trigger is the remaining loss")
    ap.add_argument("--near_frac", type=float, default=0.0,
                    help="fraction of envs spawned in the point-blank bucket (0.4-1.2 m); the "
                         "log-uniform main range leaves that regime effectively untrained")
    ap.add_argument("--far_frac", type=float, default=0.0,
                    help="fraction of envs spawned beyond the main range (7.7-12 m), which is where "
                         "the OOD gate currently loses 65%%")
    ap.add_argument("--spin_max", type=float, default=None,
                    help="cap the curriculum's top spin (goal 16 stage 9 allows extending the range; "
                         "the OOD gate tests 22/25/30 rad/s against a 20 rad/s training ceiling)")
    ap.add_argument("--fire_freeze_iters", type=int, default=0,
                    help="pin the fire logit at --init_fire_logit for the first N iterations, then "
                         "release the head.  Measured: the trained trigger fires 6.8-7.3 of the 9.1-9.6 "
                         "shots the gate allows, and each extra gated shot is worth about +2.9 raw reward")
    ap.add_argument("--jerk_penalty", type=float, default=None,
                    help="price on |delta - delta_prev| (the environment default is -0.02, which is "
                         "negligible).  Measured on v26: a 2.5 cm correction still costs 2 hits/episode "
                         "at static because a *jittering* command closes the 3 deg gate 17%% more often")
    ap.add_argument("--ema_decay", type=float, default=None,
                    help="exponential moving average of the parameters (e.g. 0.99 = the last ~100 "
                         "iterations).  The end-of-run weights are one sample; today the same recipe "
                         "gave 26.19 vs 22.70 hits/episode on two seeds, so the EMA is the cheap "
                         "variance reducer -- it is what gets saved as the checkpoint when set")
    ap.add_argument("--joint_limit_mode", default=None, choices=("step", "event"),
                    help="how the joint-limit penalty is charged.  Measured: at point-blank range the "
                         "reference is outside the pitch limit, and the per-step form costs -38 per "
                         "episode (8x the hit reward), teaching the policy that 0.4-0.5 m is a trap")
    ap.add_argument("--fire_bc_weight", type=float, default=0.0,
                    help="behaviour-cloning pull on the trigger towards 'fire' (see PpoCfg).  Measured: "
                         "the learned trigger skips 20-25%% of the shots the gate allows, and the skipped "
                         "ones are better than the ones it takes")
    ap.add_argument("--damping_ratio", type=float, nargs="+", default=None,
                    help="closed-loop shape axis (goal 12/21): one value pins zeta, two make a per-env "
                         "range.  1.0 is the historical first-order model that cannot overshoot at any "
                         "bandwidth; below 1 opens the second-order branch that reproduces the real "
                         "axis (25.8 %% on a 0.2 rad step).  Kept out of the recipe until 2026-09-24, "
                         "which is why the delivered arms never saw it -- and why this flag had to be "
                         "added before the shape experiment could be run at all")
    ap.add_argument("--ballistic_envelope", action="store_true",
                    help="hold + disable the trigger outside ballistic/solver.py's envelope (range "
                         "0.30-20 m, |pitch| <= 1.20 rad) instead of aiming at geometries the robot cannot "
                         "solve; the bridge does this already, so training without it teaches the actor a "
                         "world the robot does not have")
    ap.add_argument("--ring_track_capture_t", action="store_true",
                    help="anchor the ring tracker's coast at the measurement's exposure time instead of the "
                         "tick it arrived on (docs/LATENCY_CURVE_20260926.md: the base's latency swing drops "
                         "from 0.155 to 0.062 and the 30 ms dip rises 0.316 -> 0.409)")
    ap.add_argument("--static_gate_omega", type=float, default=None,
                    help="train inside the deployment regime rule: while the estimated ring rate stays below "
                         "this for --static_gate_dwell_s the bridge drops the learned correction and flies "
                         "the analytic base (configs/deployment.yaml -> regime; shipped 0.5 with 0.2 s).  "
                         "Unset keeps the historical world, where every correction reaches the gimbal")
    ap.add_argument("--static_gate_dwell_s", type=float, default=0.2,
                    help="how long the estimate must stay low before the gate shuts (shipped: 0.2 s)")
    ap.add_argument("--static_gate_estimator", default="id", choices=("id", "tracker"),
                    help="which rate channel the gate reads: 'id' is the shipped plate-id one, which does "
                         "not fold at spin; 'tracker' is the twin's coasting tracker rate")
    ap.add_argument("--command_period_s", type=float, nargs="+", default=None,
                    help="command-path hold period(s) in seconds -- the NUC's loop was measured at 19-20 Hz, "
                         "i.e. 0.05 (docs/COMMAND_PATH_20260926.md); one value or a lo hi pair")
    ap.add_argument("--cmd_latency_s", type=float, nargs="+", default=None,
                    help="command transport delay(s) (ROS -> CAN -> firmware), seconds")
    ap.add_argument("--dr_extra", action="store_true",
                    help="enable the DR axes that were configured but never wired (goal 12): "
                         "PID-gain-equivalent +-20%%, muzzle dispersion 0-3 mrad, 2%% gross outliers")
    ap.add_argument("--dropout_p_max", type=float, default=0.0,
                    help="goal 12/13's sensor-DR band: with a value above `--dropout` (2%%) each "
                         "environment draws its own PnP dropout rate from [2%%, max] at reset.  The "
                         "measured band is `perception.far_dropout_p` in configs/domain_randomization.yaml "
                         "(0-17.9%%, real archive 2026-09-24); 0 keeps the fixed rate the delivered arm was "
                         "trained at, and that gap is worth 16.6%% of hits per episode "
                         "(evaluation/reports/DROPOUT_SENSITIVITY_20260924.md).")
    ap.add_argument("--two_plate_frac", type=float, default=0.0,
                    help="fraction of targets carrying only 2 armor plates (goal 9)")
    ap.add_argument("--spurious_rate_per_s", type=float, default=0.0,
                    help="enable the *measured* spurious-target model at this rate (goal 12; the model's "
                         "amplitude/duration defaults are the measured p50s).  The real logs read 11.27/min "
                         "while operating and 49.1/min conditional on being locked, i.e. 0.188-0.818 /s "
                         "(evaluation/reports/REAL_FALSE_TARGETS_20260924.md), and the measured condition "
                         "costs the delivered arm 7 %% (static) to 11 %% (10 rad/s) of its hits per episode.  "
                         "0 keeps the axis off, which is what every earlier run did")
    ap.add_argument("--spurious_rate_max", type=float, default=0.0,
                    help="upper end of the per-environment rate band; with it above --spurious_rate_per_s "
                         "each environment draws its own rate from the band, so one run covers it")
    ap.add_argument("--spin_accel_max", type=float, default=0.0,
                    help="|angular acceleration| cap in rad/s^2 (goal 9 spin accel/decel)")
    ap.add_argument("--static_frac", type=float, default=0.0,
                    help="fraction of envs kept in the slow band (0-1 rad/s) at every stage, so the "
                         "curriculum cannot make the policy forget the stationary case")
    ap.add_argument("--static_correction_penalty", type=float, default=0.0,
                    help="extra price on |correction|^2 while the target is not spinning; the head's "
                         "correction costs 0.75-2.2 hits/episode at static and earns its keep above "
                         "~2 rad/s (evaluation/reports/STATIC_GATE_20260924.md)")
    ap.add_argument("--target_motion", default="static",
                    choices=("static", "cv", "s_curve", "stop_and_go", "random_accel",
                             "constant_accel"),
                    help="target translation mode (goal 9 stages 1-2); static keeps the old twin")
    ap.add_argument("--motion_curriculum", action="store_true",
                    help="raise the target motion with the stage instead of fixing it: stages 0-1 "
                         "static, 2-4 constant velocity, 5+ complex translation (goal 16)")
    args = ap.parse_args(argv)
    if int(args.num_envs) < 2048:
        # The ENVIRONMENT alone is faster on CPU at this size (a step is launch-bound), but a training
        # iteration is dominated by the PPO update, which is much faster on the GPU -- measured end to
        # end: 256 envs 0.674 it/s on CPU against 0.749 on CUDA, 2048 envs 0.161 against 0.542.  So the
        # throughput lever is the batch size, not the device, and switching to CPU would make training
        # SLOWER.  (An earlier version of this note said the opposite because it generalised the
        # environment-only benchmark; the numbers above are from the training loop itself.)
        print(f"[train] note: {args.num_envs} envs gives ~{int(round(args.num_envs * 24))} transitions "
              f"per update; measured training throughput at 2048 envs is ~5.8x the 256-env rate, so the "
              f"lever here is --num-envs, not --device")

    # One home per number: the band comes from the shared DR config, so this note cannot drift from it.
    band_lo, band_hi = measured_dropout_band()
    if float(args.dropout_p_max) <= float(ChainVecCfg().dropout_p):
        print(f"[train] note: PnP dropout is fixed at {ChainVecCfg().dropout_p:.1%}; the *measured* band is "
              f"{band_lo:.1%}-{band_hi:.1%} (configs/domain_randomization.yaml, real archive 2026-09-24) and "
              f"the delivered arm trained the same way.  The measured cost of that gap is -16.6 % hits per "
              f"episode (evaluation/reports/DROPOUT_SENSITIVITY_20260924.md); pass "
              f"--dropout_p_max {band_hi:g} to train inside the measured band.")

    rl = load_config("rl")
    torch.manual_seed(args.seed)
    np.random.seed(args.seed)
    cfg = ChainVecCfg(residual_on_analytic_lead=not args.absolute_action,
                      base_lead=args.base_lead,
                      aim_quality_weight=args.aim_shaping_weight,
                      aim_quality_tol_m=args.aim_shaping_tol,
                      correction_penalty=args.correction_penalty,
                      static_correction_penalty=float(args.static_correction_penalty),
                      max_hit_correction_m=args.max_correction,
                      near_frac=args.near_frac,
                      far_frac=args.far_frac,
                      jerk_penalty=(args.jerk_penalty if args.jerk_penalty is not None
                                    else ChainVecCfg().jerk_penalty),
                      joint_limit_mode=(args.joint_limit_mode
                                        if args.joint_limit_mode is not None
                                        else ChainVecCfg().joint_limit_mode),
                      dr_extra=bool(args.dr_extra),
                      ring_track_capture_t=bool(args.ring_track_capture_t),
                      command_period_s=_pair(args.command_period_s),
                      cmd_latency_s=_pair(args.cmd_latency_s),
                      ballistic_envelope=bool(args.ballistic_envelope),
                      static_gate_omega=args.static_gate_omega,
                      static_gate_dwell_s=float(args.static_gate_dwell_s),
                      static_gate_estimator=str(args.static_gate_estimator),
                      dropout_p_max=float(args.dropout_p_max),
                      two_plate_frac=float(args.two_plate_frac),
                      spurious_rate_per_s=float(args.spurious_rate_per_s),
                      spurious_rate_max=float(args.spurious_rate_max),
                      spin_accel_max=float(args.spin_accel_max),
                      target_motion=str(args.target_motion),
                      static_frac=float(args.static_frac),
                      damping_ratio_range=_damping_range(args.damping_ratio))
    env = ChainVecEnv(num_envs=args.num_envs, cfg=cfg, seed=args.seed, device=args.device)
    net_cfg = NetworkCfg(obs_dim=env.obs_dim, critic_obs_dim=env.critic_obs_dim,
                         gru_hidden=int(rl["gru_hidden_size"]),
                         feature_mlp=tuple(rl["feature_mlp"]),
                         head_hidden=tuple(int(h) for h in rl["aim_head"][:-1]))
    if args.init_noise_std is not None or args.max_noise_std is not None:
        net_cfg = dataclasses.replace(
            net_cfg,
            init_noise_std=(args.init_noise_std if args.init_noise_std is not None
                            else net_cfg.init_noise_std),
            max_noise_std=(args.max_noise_std if args.max_noise_std is not None
                           else net_cfg.max_noise_std))
    if args.init_fire_logit != 0.0:
        net_cfg = dataclasses.replace(net_cfg, init_fire_logit=float(args.init_fire_logit))
    policy = RecurrentActorCritic(net_cfg, zero_init_aim=not args.random_init_aim)
    ppo = RecurrentPPO(policy, PpoCfg(learning_rate=effective_learning_rate(args, rl),
                                      gamma=float(rl["gamma"]),
                                      gae_lambda=float(rl["gae_lambda"]),
                                      clip_range=float(rl["clip_range"]),
                                      entropy_coef=float(rl["entropy_coef"]),
                                      value_loss_coef=float(rl["value_loss_coef"]),
                                      epochs=int(rl["epochs"]),
                                      rollout_length=int(rl["rollout_length"]),
                                      max_grad_norm=float(rl["max_grad_norm"]),
                                      normalize_advantage=bool(rl["normalize_advantage"]),
                                      fire_bc_weight=float(args.fire_bc_weight)),
                          device=args.device)
    before = scenario_sweep(ppo, base_lead=args.base_lead)
    t0 = time.perf_counter()
    history = []
    log_path = Path(args.out).with_suffix(".history.jsonl")
    log_path.parent.mkdir(parents=True, exist_ok=True)
    ladder = ([(20.0, 0.0)] if args.no_curriculum else curriculum_ladder())
    if args.spin_max is not None:
        ladder = [(min(spin, float(args.spin_max)), thr) for spin, thr in ladder]
    stage, stage_iters = 0, 0
    env.cfg.spin_rad_s = (0.0, ladder[0][0])
    dr_scales = dr_ladder() if args.dr_curriculum else []
    if dr_scales:
        env.cfg.dr_scale = dr_scales[0]
    if args.aim_warmup_iters > 0:
        ppo.policy.set_aim_mask(0.0)
        print(f"[rl] aim warm-up: the policy emits no correction for the first "
              f"{args.aim_warmup_iters} iterations", flush=True)
    if args.fire_freeze_iters > 0:
        ppo.policy.set_fire_override(args.init_fire_logit or 1.5)
        print(f"[rl] fire freeze: logit pinned at {args.init_fire_logit or 1.5} for the first "
              f"{args.fire_freeze_iters} iterations", flush=True)
    if args.ema_decay is not None:
        ppo.enable_ema(float(args.ema_decay))
        print(f"[rl] EMA enabled (decay {args.ema_decay})", flush=True)
    for chunk in range(args.iterations):
        if args.fire_freeze_iters > 0 and chunk == args.fire_freeze_iters:
            ppo.policy.set_fire_override(None)
            print("[rl] fire freeze done: the trigger head decides again", flush=True)
        if args.aim_warmup_iters > 0 and chunk == args.aim_warmup_iters:
            ppo.policy.set_aim_mask(None)
            ppo.policy.rezero_aim_head()
            print("[rl] aim warm-up done: head re-zeroed and opened", flush=True)
        history.extend(ppo.train(env, iterations=1, reset_env=(chunk == 0)))
        stage_iters += 1
        entry = history[-1]
        if stage < len(ladder) - 1 and stage_iters >= args.stage_eval_every:
            gate = deterministic_hit_rate(ppo, env, steps=args.stage_eval_steps)
            threshold = ladder[stage][1] * args.stage_threshold_scale
            advance, reason = should_advance_stage(gate, threshold, stage_iters, args.stage_cap)
            if advance:
                stage += 1
                stage_iters = 0
                env.cfg.spin_rad_s = (0.0, ladder[stage][0])
                if args.motion_curriculum:
                    env.cfg.target_motion = ("static" if stage <= 1 else
                                             ("cv" if stage <= 4 else "random_accel"))
                    print(f"[rl] motion curriculum -> {env.cfg.target_motion}", flush=True)
                if dr_scales:
                    env.cfg.dr_scale = dr_scales[min(stage, len(dr_scales) - 1)]
                print(f"[rl] curriculum -> stage {stage}: spin<={ladder[stage][0]:.1f} "
                      f"(gate {gate:.3f} vs {threshold:.2f} by {reason})"
                      + (f" dr_scale={env.cfg.dr_scale:.2f}" if dr_scales else ""), flush=True)
        if chunk % 10 == 0 or chunk == args.iterations - 1:
            info = env._info()
            # the chunk's own counter restarts at 1, so log the *global* iteration
            line = {"iteration": len(history), "mean_reward": entry["mean_reward"],
                    "policy_loss": entry["policy_loss"], "value_loss": entry["value_loss"],
                    "kl": entry["kl"], "train_hit_rate": info["hit_rate"],
                    "spin_max_rad_s": env.cfg.spin_rad_s[1], "stage": stage,
                    "wall_s": time.perf_counter() - t0}
            with log_path.open("a", encoding="utf8") as handle:     # survives an interrupted run
                handle.write(json.dumps(line) + "\n")
            print(f"[rl] iter {len(history):4d} reward={entry['mean_reward']:+.4f} "
                  f"hit={info['hit_rate']:.3f} kl={entry['kl']:+.4f} "
                  f"t={line['wall_s']:.0f}s", flush=True)
    wall = time.perf_counter() - t0
    after = scenario_sweep(ppo, base_lead=args.base_lead)
    health: dict = {}
    if args.health_check:
        policy_hits = float(sum(row["hits"] for row in after.values()))
        base_hits = analytic_base_hits(args.base_lead, num_envs=min(int(env.num_envs), 128),
                                       device=str(ppo.device))
        health = {"policy_hits_per_episode": policy_hits, "base_hits_per_episode": base_hits,
                  "ratio": (policy_hits / base_hits) if base_hits > 0 else float("nan"),
                  "collapse_suspected": collapse_suspected(policy_hits, base_hits)}
        print(f"[rl] health: policy={policy_hits:.2f} hits/ep vs base={base_hits:.2f} "
              f"(ratio {health['ratio']:.2f})"
              + ("  *** COLLAPSE SUSPECTED ***" if health["collapse_suspected"] else ""), flush=True)
    import dataclasses
    # goal 0.15: say out loud which task this checkpoint is.  Measured 2026-09-25: the *default* base here is
    # `cv` while the delivered recipe trains `ring_track`, so a bare run trains a different task -- nothing
    # said so before, and an evaluation could then score the wrong one (the guard in common/task_identity.py
    # now refuses that combination, but the operator should see it at training time too).
    print("[rl] task: " + ", ".join(f"{key}={value}" for key, value in
                                    (("base_lead", cfg.base_lead), ("near_frac", cfg.near_frac),
                                     ("far_frac", cfg.far_frac), ("dropout_p", cfg.dropout_p),
                                     ("spin_rad_s", cfg.spin_rad_s))))
    ppo.save(args.checkpoint, net_cfg, task=dataclasses.asdict(cfg))
    # The recipe, recorded with the artefact.  Without it a run cannot prove which configuration produced
    # it, which is the defect that has already produced one wrong verdict in this repo (a report quoting
    # another arm's numbers because the JSON did not say which arm it was) -- and it is the prerequisite for
    # attributing a single-axis experiment such as the closed-loop shape.
    recipe = build_recipe(env, args, rl)
    report = {
        "iterations": args.iterations,
        "num_envs": args.num_envs,
        "seed": args.seed,
        "device": str(args.device),
        "wall_s": wall,
        "iterations_per_s": args.iterations / max(wall, 1e-9),
        "train_history_tail": history[-5:],
        "scenarios_before_training": before,
        "scenarios_after_training": after,
        "health": health,
        "network": {"obs_dim": env.obs_dim, "critic_obs_dim": env.critic_obs_dim,
                    "gru_hidden": net_cfg.gru_hidden},
        "checkpoint": args.checkpoint,
        "recipe": recipe,
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print("[rl] " + json.dumps({k: report[k] for k in
                                ("iterations", "wall_s", "iterations_per_s")}, indent=2))
    for name in before:
        print(f"[rl] {name:16s} before={before[name]['hit_rate']:.3f} "
              f"after={after[name]['hit_rate']:.3f} shots={after[name]['shots']:.1f}")
    if args.health_check and args.abort_on_collapse and health.get("collapse_suspected"):
        print("[rl] aborting with exit 3: the policy collapsed and --abort_on_collapse is set",
              flush=True)
        return 3
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
