"""One-command acceptance bundle for a checkpoint (goal §19/§21/§23/§32).

    python scripts/eval_checkpoint.py --checkpoint checkpoints/best_actor_v9_s7.pt \
        --onnx exports/actor_v9_s7.onnx --out evaluation/reports/eval_v9_s7.json

Everything an arm of the experiment matrix needs to be judged, in one artefact:

* **strict comparison** (§19): 3 evaluation seeds x 128 envs x 200 steps, one control step = 10 ms,
  GRU hidden state threaded, baselines run *without* the environment's analytic lead (they build the
  whole aim point themselves).  Reports A (constant velocity), B (ring model), Z (delta=0) and the
  policy.
* **delta=0 ablation** (§7 of the phase report): the same policy with its hit-point correction forced
  to zero, keeping the learned trigger -- separates "bad trigger" from "bad aim".
* **MuJoCo sim2sim** (§20-§22, optional): the exported ONNX in the independent engine, learned and
  forced fire, at the twin's camera cadence.

The numbers are measured, never invented; a missing ONNX simply omits that block.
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
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from compare_baselines import _constant_velocity, _ring_model, _straight   # noqa: E402
from final_comparison import rl_action_fn                                  # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv         # noqa: E402
from policies.networks import NetworkCfg, RecurrentActorCritic             # noqa: E402
from common.task_identity import verify_task                               # noqa: E402


def load_policy(path: str, base_lead: str = "ring_track") -> RecurrentActorCritic:
    payload = torch.load(path, map_location="cpu", weights_only=False)
    verify_task(payload, base_lead)      # goal 0.15: refuse to score a different task silently
    policy = RecurrentActorCritic(NetworkCfg(**payload["network"]))
    policy.load_state_dict(payload["policy"])
    return policy.eval()


def rollout(cfg: ChainVecCfg, fn, num_envs: int, steps: int, seed: int,
            base_lead: bool | None = None) -> dict:
    if base_lead is not None:
        cfg = dataclasses.replace(cfg, residual_on_analytic_lead=base_lead)
    env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
    env.reset()
    info: dict = {}
    for _ in range(steps):
        _, _, _, _, _, info = env.step(fn(env))
    return {"hit_rate": float(info["hit_rate"]), "shots": float(info["shots"]),
            "hits": float(info["hits"]), "aim_error_deg": float(info["aim_error_deg"]),
            # goal 18's metric set travels with every rollout
            **{k: float(info[k]) for k in
               # first_hit_fraction is the *episode-level* metric: a pooled hit rate cannot tell a
               # uniform drop from an all-or-nothing one, and goal 18 asks for per-episode outcome
               ("shots_per_hit", "center_hit_rate", "damage_per_second", "time_to_first_hit_s",
                "first_hit_fraction", "tracking_error_deg", "saturation_rate", "joint_limit_events",
                "fire_while_invalid", "dropout_recovery_s", "measurement_valid_rate",
                "mean_episode_reward",
                # goal 18's per-axis split and miss rate, so a bundle carries which axis lagged
                "yaw_tracking_error_deg", "pitch_tracking_error_deg", "miss_rate")
               if k in info}}


def instrumented_policy_fn(policy: RecurrentActorCritic, norm_log: list[float]):
    """Same as ``rl_action_fn`` but records the GRU hidden-state norm (goal 35, debug only)."""

    state: dict = {"hidden": None, "last_step": None}

    def fn(env: ChainVecEnv):
        obs = torch.as_tensor(env._obs(), dtype=torch.float32)
        critic = torch.as_tensor(env._critic_obs(obs), dtype=torch.float32)
        if state["hidden"] is None:
            state["hidden"] = policy.initial_hidden(obs.shape[0], obs.device)
        steps = env.step_count.detach().cpu()
        masks = None
        if state["last_step"] is not None:
            masks = 1.0 - (steps < state["last_step"]).to(torch.float32)
        state["last_step"] = steps
        with torch.no_grad():
            action, _, _, hidden = policy.act(obs, critic, state["hidden"], masks,
                                              deterministic=True)
        state["hidden"] = hidden
        norm_log.append(float(hidden[0].norm(dim=-1).mean()))
        return action.numpy()

    return fn


def zero_delta_fn(policy: RecurrentActorCritic):
    inner = rl_action_fn(policy, memory=True)

    def fn(env: ChainVecEnv):
        action = np.asarray(inner(env)).copy()
        action[:, :3] = 0.0
        return action

    return fn


def _pair(values) -> tuple[float, float]:
    """One or two floats -> a (lo, hi) range for the config (a single value is a degenerate range)."""

    if values is None:
        return (0.0, 0.0)
    vals = [float(v) for v in values]
    return (vals[0], vals[0]) if len(vals) == 1 else (vals[0], vals[1])


def _damping_range(values) -> tuple[float, float]:
    """One value means a fixed plant, two mean a per-env range (goal 12 shape axis)."""
    if not values:
        return (1.0, 1.0)
    if len(values) == 1:
        return (float(values[0]), float(values[0]))
    return (float(values[0]), float(values[1]))

def twin_rows_for(cfg: ChainVecCfg, policy: RecurrentActorCritic, args) -> dict:
    """Every twin column for one configuration: one spin, one distance setting.

    Extracted so ``--twin_on_grid`` can run the whole set once per distance and average it, which is the
    only way the twin columns and the MuJoCo block describe one scenario (goal §20-§22): the MuJoCo block
    takes one distance per run, so a twin column scored on its own continuous distance draw is answering
    a different question (measured 2026-09-25, docs/SIM2SIM_DISTANCE_GRID_20260925.md).
    """

    row: dict = {}
    for name, fn, base in (("A_cv", _constant_velocity, False),
                           ("B_ring", _ring_model, False),
                           ("Z_delta0", _straight, False),
                           # E = the environment's own analytic lead with delta=0, always firing:
                           # the base the actor is handed, so "did the RL add value on top of what
                           # it was given" has a number.
                           ("E_env_base", _straight, True),
                           ("policy", rl_action_fn(policy, memory=True), None),
                           ("policy_zero_delta", zero_delta_fn(policy), None)):
        norm_log: list[float] = []
        if name == "policy" and args.hidden_stats:
            fn = instrumented_policy_fn(policy, norm_log)
        if name == "E_env_base":
            runs = [rollout(cfg, fn, args.num_envs, args.steps, s, base_lead=None)
                    for s in args.eval_seeds]
        else:
            runs = [rollout(cfg, fn, args.num_envs, args.steps, s, base_lead=base)
                    for s in args.eval_seeds]
        rates = [r["hit_rate"] for r in runs]
        row[name] = {"mean": float(np.mean(rates)), "spread": float(np.max(rates)
                                                                    - np.min(rates)),
                     "shots": float(np.mean([r["shots"] for r in runs])),
                     # hit_rate is hits/shots, so a policy that fires rarely can look good while
                     # doing less damage.  The goal's objective is damage per time, so the
                     # absolute hit count per episode is reported next to it (goal 14/18).
                     "hits_per_episode": float(np.mean([r["hits"] for r in runs]))}
        if norm_log:
            row[name]["hidden_norm_mean"] = float(np.mean(norm_log))
            row[name]["hidden_norm_p95"] = float(np.percentile(norm_log, 95))
            row[name]["hidden_norm_max"] = float(np.max(norm_log))
    return row


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--onnx", default=None)
    ap.add_argument("--spins", type=float, nargs="+", default=[0.0, 5.0, 10.0, 15.0, 20.0])
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--eval-seeds", type=int, nargs="+", default=[1, 2, 3])
    ap.add_argument("--out", default=None)
    ap.add_argument("--skip_mujoco", action="store_true")
    ap.add_argument("--hidden_stats", action="store_true",
                    help="also record the GRU hidden-state norm (goal 35; debug only)")
    ap.add_argument("--base_lead", default="cv", choices=("cv", "ring", "ring_track", "none"),
                    help="analytic base the policy was trained to correct.  Must match training: a "
                         "ring-trained actor evaluated on the CV base (or the reverse) is scored "
                         "against a different task.  Baselines are unaffected (they build their own "
                         "aim point with the environment's lead switched off).")
    ap.add_argument("--near_frac", type=float, default=0.0,
                    help="distance-bucket fractions the policy was *trained* with; pass them so the "
                         "evaluation uses the same distance distribution (v24 trains with 0.2/0.2)")
    ap.add_argument("--far_frac", type=float, default=0.0)
    # Goal 12/13: the axes that moved behind switches are only measurable if the *evaluation* can
    # turn them on too.  Without these, "what does this checkpoint cost under full DR" could only be
    # read off a training run's own before/after lines, i.e. never for the delivered artefact and
    # never for two arms side by side.  Every default here is neutral, so existing invocations score
    # exactly what they scored before.
    ap.add_argument("--ballistic_envelope", action="store_true",
                    help="enforce ballistic/solver.py's envelope on the twin side too (the harness refuses "
                         "those geometries already)")
    ap.add_argument("--ring_track_capture_t", action="store_true",
                    help="anchor the ring tracker's coast at the measurement's exposure time instead of the "
                         "tick it arrived on (docs/LATENCY_CURVE_20260926.md: the base's latency swing drops "
                         "from 0.155 to 0.062 and the 30 ms dip rises 0.316 -> 0.409)")
    ap.add_argument("--static_gate_omega", type=float, default=None,
                    help="model the deployment regime rule (configs/deployment.yaml -> regime) on the twin "
                         "side: while the estimated ring rate stays below this for --static_gate_dwell_s the "
                         "learned correction is dropped.  Unset scores the pre-2026-09-26 world")
    ap.add_argument("--static_gate_dwell_s", type=float, default=0.2)
    ap.add_argument("--static_gate_estimator", default="id", choices=("id", "tracker"),
                    help="'id' is the shipped plate-id channel; 'tracker' is the twin's coasting tracker")
    ap.add_argument("--command_period_s", type=float, nargs="+", default=None,
                    help="command-path hold period(s) in seconds -- the NUC's loop was measured at 19-20 Hz, "
                         "i.e. 0.05 (docs/COMMAND_PATH_20260926.md); one value or a lo hi pair")
    ap.add_argument("--cmd_latency_s", type=float, nargs="+", default=None,
                    help="command transport delay(s) (ROS -> CAN -> firmware), seconds")
    ap.add_argument("--dr_extra", action="store_true",
                    help="score under the goal-12 axes wired today: PID-gain-equivalent +/-20%%, "
                         "muzzle dispersion 0-3 mrad, 2%% gross outliers, mass 0.7-1.3x, damping "
                         "0.4-2.0x, backlash 0-2 mrad, barrel alignment +/-0.2 deg, muzzle offset "
                         "+/-5 mm")
    ap.add_argument("--two_plate_frac", type=float, default=0.0,
                    help="fraction of environments carrying 2 armour plates (goal 9); match the value "
                         "the arm trained with")
    ap.add_argument("--dropout_p", type=float, default=None,
                    help="fixed per-frame PnP dropout rate.  The delivered arm trained with the 2 %% "
                         "default while the archived real capture measured 17.9 %% of output ticks with no "
                         "usable target, so the level is a deployment question, not only a training one")
    ap.add_argument("--dropout_p_max", type=float, default=0.0,
                    help="goal 12/13 dropout band the arm trained with: when above the 2%% default, "
                         "each environment draws its own PnP dropout rate from [2%%, max] at reset")
    ap.add_argument("--spin_accel_max", type=float, default=0.0,
                    help="|angular acceleration| cap in rad/s^2 (goal 9 spin accel/decel)")
    ap.add_argument("--static_frac", type=float, default=0.0,
                    help="fraction of environments held in the 0-1 rad/s slow band (goal 16)")
    ap.add_argument("--target_motion", default="static",
                    choices=("static", "cv", "constant_accel", "s_curve", "stop_and_go",
                             "random_accel"),
                    help="target translation mode (goal 9); match the arm's training value")
    ap.add_argument("--damping_ratio", type=float, nargs="+", default=None,
                    help="closed-loop shape axis (twin plant): 1.0 = the historical no-overshoot lag, "
                         "below 1 opens the second-order branch that reproduces the real axis; a pair "
                         "means a per-env range, e.g. --damping_ratio 0.5 1.0")
    ap.add_argument("--mujoco_distances", type=float, nargs="+", default=[5.0],
                    help="distances the MuJoCo block is scored at (mean over them).  The twin side "
                         "samples whatever distance distribution the arm trained on, so an arm with "
                         "--near_frac/--far_frac buckets must be scored at more than one distance.")
    ap.add_argument("--twin_on_grid", action="store_true",
                    help="score every twin column at the *same* distances as the MuJoCo block (equal-weight "
                         "mean over --mujoco_distances) instead of letting each environment draw its own "
                         "range.  Without it the two halves of this file answer different distance "
                         "questions: docs/SIM2SIM_DISTANCE_GRID_20260925.md")
    ap.add_argument("--mujoco_distance_mix", action="store_true",
                    help="score the MuJoCo block over the twin's own range mix (the log-uniform quantiles "
                         "of its bucket config) instead of the single --mujoco_distances list.  Without "
                         "this the twin column samples the training distribution while the MuJoCo column "
                         "sits at 5 m -- the same 'two different questions' defect the section 22 table "
                         "had, measured at 0.029 (Static) and 0.081 (10 rad/s) on 2026-09-25")
    args = ap.parse_args(argv)
    if args.mujoco_distance_mix:
        from sim2sim_acceptance_table import distance_mix
        args.mujoco_distances = distance_mix(args.near_frac, args.far_frac)
        print(f"[eval] MuJoCo distances from the twin's bucket mix: {args.mujoco_distances}")
    policy = load_policy(args.checkpoint, args.base_lead)
    report: dict = {"checkpoint": args.checkpoint, "num_envs": args.num_envs,
                    "steps": args.steps, "eval_seeds": args.eval_seeds, "strict": {},
                    "ablation_delta_zero": {}, "mujoco": {},
                    # the distribution this checkpoint was scored on, so the number cannot be
                    # silently compared against a rollout that used different DR switches
                    "scored_with": {"base_lead": args.base_lead, "dr_extra": bool(args.dr_extra),
                                    "two_plate_frac": float(args.two_plate_frac),
                                    "spin_accel_max": float(args.spin_accel_max),
                                    "static_frac": float(args.static_frac),
                                    "dropout_p_max": float(args.dropout_p_max),
                                    "dropout_p": (None if args.dropout_p is None
                                                  else float(args.dropout_p)),
                                    "target_motion": args.target_motion,
                                    "near_frac": float(args.near_frac),
                                    "far_frac": float(args.far_frac),
                                     "twin_on_grid": bool(args.twin_on_grid),
                                    # the MuJoCo block's own protocol: it runs shorter episodes than the
                                    # acceptance table (3 s against 6 s) and, with --mujoco_distance_mix,
                                    # the twin's range mix instead of a single 5 m column
                                    "mujoco_seconds": 3.0,
                                    "mujoco_distances": [float(value) for value in args.mujoco_distances],
                                    # The closed-loop shape axis.  A score produced at zeta=0.6 looks
                                    # exactly like one produced at 1.0 unless the file says which shape
                                    # it was measured on: on 2026-09-24 the four eval_damping_* totals
                                    # were re-added by hand, three came out ~1 hit/episode too high, and
                                    # the headline claim had to be retracted.
                                    "damping_ratio_range": list(_damping_range(args.damping_ratio)),
                                    # the deployment regime rule, when it is modelled at all.  It has to be
                                    # scored in *both* columns of this bundle: a gated twin against an
                                    # ungated MuJoCo block is the "two different questions" family again.
                                    "static_gate_omega": args.static_gate_omega,
                                    "static_gate_dwell_s": (float(args.static_gate_dwell_s)
                                                            if args.static_gate_omega is not None else None),
                                    "static_gate_estimator": (args.static_gate_estimator
                                                              if args.static_gate_omega is not None
                                                              else None),
                                    # the command path, in the same words on both sides (the MuJoCo block
                                    # gets the range's midpoint, see the harness block below)
                                    "command_period_s": list(_pair(args.command_period_s)),
                                    "cmd_latency_s": list(_pair(args.cmd_latency_s)),
                                    "ballistic_envelope": bool(args.ballistic_envelope),
                                    "ring_track_capture_t": bool(args.ring_track_capture_t)}}
    grid: list = ([float(d) for d in args.mujoco_distances] if args.twin_on_grid else [None])
    for spin in args.spins:
        key = f"spin_{spin:g}_rad_s"
        per_distance: list = []
        for distance in grid:
            cfg = ChainVecCfg(spin_rad_s=(spin, spin),
                              episode_seconds=args.steps / ChainVecCfg().control_hz,
                              base_lead=args.base_lead,
                              near_frac=(0.0 if distance is not None else args.near_frac),
                              far_frac=(0.0 if distance is not None else args.far_frac),
                              **({} if distance is None
                                 else {"distance_m": (float(distance), float(distance))}),
                              dr_extra=bool(args.dr_extra),
                              two_plate_frac=float(args.two_plate_frac),
                          ring_track_capture_t=bool(args.ring_track_capture_t),
                          command_period_s=_pair(args.command_period_s),
                          cmd_latency_s=_pair(args.cmd_latency_s),
                          ballistic_envelope=bool(args.ballistic_envelope),
                          static_gate_omega=args.static_gate_omega,
                          static_gate_dwell_s=float(args.static_gate_dwell_s),
                          static_gate_estimator=str(args.static_gate_estimator),
                              spin_accel_max=float(args.spin_accel_max),
                              static_frac=float(args.static_frac),
                              dropout_p_max=float(args.dropout_p_max),
                              **({} if args.dropout_p is None else {"dropout_p": float(args.dropout_p)}),
                              target_motion=args.target_motion,
                              damping_ratio_range=_damping_range(args.damping_ratio))
            per_distance.append(twin_rows_for(cfg, policy, args))
        if len(per_distance) == 1:
            row = per_distance[0]
        else:
            # every field is a rate or a count per episode, so the equal-weight mean over the grid is the
            # same reduction the MuJoCo block does over its distances
            row = {name: {field: float(np.mean([entry[name][field] for entry in per_distance]))
                          for field in per_distance[0][name]} for name in per_distance[0]}
        report["strict"][key] = {k: v for k, v in row.items()
                                 if k in ("A_cv", "B_ring", "Z_delta0", "E_env_base", "policy")}
        report["ablation_delta_zero"][key] = {"policy": row["policy"],
                                              "policy_zero_delta": row["policy_zero_delta"]}
    if args.onnx and not args.skip_mujoco and Path(args.onnx).exists():
        from simsim_mujoco.sim2sim_eval import BaselinePolicy, ForceFirePolicy, OnnxPolicy, run_scenario

        # the same rule in this column as in the twin columns (see `scored_with` above)
        gate_mj = ({} if args.static_gate_omega is None else
                   {"static_gate_omega": args.static_gate_omega,
                    "gate_dwell_s": args.static_gate_dwell_s,
                    "gate_estimator": "id" if args.static_gate_estimator == "id" else "naive"})
        # ...and so does the measured command path: the twin columns have had it since
        # `--command_period_s` landed, and a command that is held on one side of a gap only is a
        # different question.  The twin takes a (lo, hi) range and the harness a single number, so the
        # harness gets the range's midpoint and `scored_with` records both.
        if args.command_period_s:
            lo, hi = _pair(args.command_period_s)
            gate_mj["command_period_s"] = 0.5 * (lo + hi)
        if args.cmd_latency_s:
            lo, hi = _pair(args.cmd_latency_s)
            gate_mj["cmd_latency_s"] = 0.5 * (lo + hi)
        for spin in (0.0, 10.0, 20.0):
            key = f"spin_{spin:g}_rad_s"
            # the MuJoCo block must use the same base as the twin block, otherwise a ring_track policy
            # is scored on the CV base and reads 0.000 (this exact defect appeared twice today)
            # a few seconds of MuJoCo is 20-50 shots, so one seed carries ~+-0.15 of shot noise;
            # average three seeds and keep the spread next to the number
            def _runs(factory, seeds=(0, 1, 2)):
                return [run_scenario(spin, factory(), seconds=3.0, camera_hz=30.0, seed=int(s),
                                     base_lead=args.base_lead, distance_m=float(d), **gate_mj)
                        for s in seeds for d in args.mujoco_distances]

            learned = _runs(lambda: OnnxPolicy(args.onnx))
            forced = _runs(lambda: ForceFirePolicy(OnnxPolicy(args.onnx)))
            straight = _runs(BaselinePolicy)

            def _summarize(runs: list[dict]) -> dict:
                rates = [float(r["hit_rate"]) for r in runs]
                return {"hit_rate": float(np.mean(rates)), "spread": float(max(rates) - min(rates)),
                        "shots": float(np.mean([float(r["shots"]) for r in runs]))}

            report["mujoco"][key] = {
                "learned_fire": _summarize(learned),
                "forced_fire": _summarize(forced),
                "delta0": _summarize(straight),
            }
    out = Path(args.out) if args.out else (ROOT / "evaluation" / "reports"
                                           / f"eval_{Path(args.checkpoint).stem}.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    sw = report["scored_with"]
    print(f"[eval] scored_with base_lead={sw['base_lead']} dr_extra={sw['dr_extra']} "
          f"two_plate_frac={sw['two_plate_frac']:g} spin_accel_max={sw['spin_accel_max']:g} "
          f"static_frac={sw['static_frac']:g} target_motion={sw['target_motion']} "
          f"near/far={sw['near_frac']:g}/{sw['far_frac']:g}")
    print(f"{'scenario':16s} {'A':>6s} {'B':>6s} {'Z':>6s} {'E':>6s} {'policy':>7s} {'pol_d0':>7s}  "
          f"{'hits/ep(RL)':>11s} {'hits/ep(d0)':>11s} {'hits/ep(E)':>10s}")
    for key, row in report["strict"].items():
        abl = report["ablation_delta_zero"][key]
        print(f"{key:16s} {row['A_cv']['mean']:6.3f} {row['B_ring']['mean']:6.3f} "
              f"{row['Z_delta0']['mean']:6.3f} {row['E_env_base']['mean']:6.3f} "
              f"{row['policy']['mean']:7.3f} "
              f"{abl['policy_zero_delta']['mean']:7.3f}  "
              f"{row['policy']['hits_per_episode']:11.2f} "
              f"{abl['policy_zero_delta']['hits_per_episode']:11.2f} "
              f"{row['E_env_base']['hits_per_episode']:10.2f}")
    if report["mujoco"]:
        print(f"{'mujoco':16s} {'learned':>7s} {'forced':>7s} {'d0':>6s}")
        for key, row in report["mujoco"].items():
            print(f"{key:16s} {row['learned_fire']['hit_rate']:7.3f} "
                  f"{row['forced_fire']['hit_rate']:7.3f} {row['delta0']['hit_rate']:6.3f}")
    print(f"[eval] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
