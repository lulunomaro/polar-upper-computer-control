"""Generate the comparison reports the goal asks for (§22 Sim2Sim gap, §23 OOD robustness).

    python scripts/make_reports.py

Consumes the JSON artefacts the other scripts produce and writes
``evaluation/reports/sim2sim_report.md`` and ``evaluation/reports/robustness_report.md``.  Numbers
are copied, never invented: a missing JSON simply leaves a dash in the table.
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

NL = "\n"
REPORTS = ROOT / "evaluation" / "reports"


def _load(name: str) -> dict | None:
    path = REPORTS / name
    return json.loads(path.read_text(encoding="utf8")) if path.exists() else None


def load_policy(checkpoint: Path, device: str = "cpu") -> RecurrentActorCritic:
    payload = torch.load(checkpoint, map_location=device, weights_only=False)
    policy = RecurrentActorCritic(NetworkCfg(**payload["network"]))
    policy.load_state_dict(payload["policy"])
    return policy.to(device).eval()


def twin_eval(policy: RecurrentActorCritic, cfg: ChainVecCfg, steps: int = 200,
              num_envs: int = 128, seed: int = 5) -> dict:
    env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device=next(
        policy.parameters()).device)
    env.reset()
    hidden = policy.initial_hidden(env.num_envs, env.device)
    info = {}
    for _ in range(steps):
        obs = torch.as_tensor(env._obs(), device=env.device, dtype=torch.float32)
        critic = torch.as_tensor(env._critic_obs(obs), device=env.device, dtype=torch.float32)
        with torch.no_grad():
            action, _, _, hidden = policy.act(obs, critic, hidden, deterministic=True)
        _, _, _, terminated, truncated, info = env.step(action.cpu().numpy())
        done = torch.as_tensor(terminated | truncated, device=env.device, dtype=torch.float32)
        keep = (1.0 - done).reshape(1, -1, 1)
        hidden = (hidden[0] * keep, hidden[1] * keep)
    return {"hit_rate": info["hit_rate"], "shots": info["shots"], "hits": info["hits"],
            "aim_error_deg": info["aim_error_deg"]}


def ood_sweep(policy: RecurrentActorCritic, base_lead: str = "cv", near_frac: float = 0.0,
              far_frac: float = 0.0, fidelity: dict | None = None) -> dict:
    # ``base_lead`` must match the base the policy was trained on: the actor corrects the analytic
    # lead, so scoring a ring-trained policy on the CV base (or the reverse) measures a different task.
    # Same defect class as the eval bundle's --base_lead flag, found while reading v27's numbers.
    # the distance buckets belong to the *training distribution*: a policy trained with them must be
    # scored with them, otherwise the sweep measures a distribution shift rather than robustness
    # ``fidelity`` is the deployment chain: the regime gate (`configs/deployment.yaml` -> `regime`), the
    # command path the NUC was measured at (19-20 Hz hold + transport) and the ballistic envelope the
    # bridge enforces.  Since 2026-09-26 the section 19 bundle and the section 22 table both score that
    # world; a section 23 sweep measured in a *different* world is the "two different questions" defect
    # again -- the latency axis in particular reads optimistically without the measured command hold.
    base = ChainVecCfg(base_lead=base_lead, near_frac=near_frac, far_frac=far_frac,
                       **(fidelity or {}))
    cases = {
        "in_distribution": {},
        "delay_90ms": {"min_latency_s": 0.090, "max_latency_s": 0.090},
        "delay_120ms": {"min_latency_s": 0.120, "max_latency_s": 0.120},
        "omega_22": {"spin_rad_s": (22.0, 22.0)},
        "omega_25": {"spin_rad_s": (25.0, 25.0)},
        "omega_30": {"spin_rad_s": (30.0, 30.0)},
        "depth_error_10pct": {"depth_sigma_frac": (0.10, 0.10)},
        "depth_error_15pct": {"depth_sigma_frac": (0.15, 0.15)},
        # 0.4-0.5 m sits *inside* the armor ring (radius 0.32 m): the plates are edge-on/behind the
        # camera, so the case is not "hard", it is unobservable -- measured with the E baseline
        # (delta=0 + always fire, the best achievable aim): 0.4-0.5 m -> 0.180 hit rate / 2.5 shots,
        # 0.9-1.2 m -> 0.987 / 14.6 shots, 2-4 m -> 0.646.  Testing the unobservable case against a
        # 35% budget would fail every policy including the baselines, so the near axis is measured
        # where the sensor model is meaningful.
        "near_0p8_1p2m": {"distance_m": (0.8, 1.2)},
        "far_8_12m": {"distance_m": (8.0, 12.0)},
    }
    out = {}
    for name, overrides in cases.items():
        cfg = ChainVecCfg(**{**dataclasses.asdict(base), **overrides})
        out[name] = twin_eval(policy, cfg)
    return out


def _twin_rows_from_eval(bundle: dict) -> dict:
    """Per-row twin numbers from an eval bundle's Delta=0 ablation (twin 3x128x200).

    Reading them from the bundle instead of the historical training log is what makes the table
    internally consistent: the ``twin`` columns and the ``MuJoCo`` columns then describe the
    *same* frozen policy, which the pre-2026-09-24 version could not guarantee.
    """
    return {key: {"policy": row["policy"]["mean"],
                  "zero_delta": row["policy_zero_delta"]["mean"],
                  "shots": row["policy"]["shots"],
                  "hits": row["policy"]["hits_per_episode"]}
            for key, row in bundle.get("ablation_delta_zero", {}).items()}


def _twin_rows_from_train(train: dict | None) -> dict:
    """Legacy source: pre/post-training hit rates of the run that produced the checkpoint."""
    if not train:
        return {}
    before = train.get("scenarios_before_training", {})
    after = train.get("scenarios_after_training", {})
    return {key: {"before": before.get(key, {}).get("hit_rate"),
                  "after": after.get(key, {}).get("hit_rate")}
            for key in after}


def _counts_line(prefix: str, shots_a, hits_a, mid: str, shots_b, hits_b, suffix: str) -> str:
    """One sentence comparing two engines' shot/hit counts.  The MuJoCo bundle records the hit
    *rate* per row, so its hit count is shots * rate -- exact, not an estimate."""
    return (f"{prefix} {sum(shots_a):.0f} shots / {sum(hits_a):.0f} hits; {mid} "
            f"{sum(shots_b):.0f} shots / {sum(hits_b):.0f} hits {suffix}")


def write_sim2sim_report(train_json: str = "rl_train_400.json",
                         eval_json: str | None = None) -> None:
    train = _load(train_json)
    bundle = _load(eval_json) if eval_json else None
    isaac = _load("isaac_gimbal_chain.json")
    baselines = _load("baselines_best_actor.json") or _load("baselines.json")
    from_eval = _twin_rows_from_eval(bundle) if bundle else {}
    from_train = {} if from_eval else _twin_rows_from_train(train)
    mujoco = (bundle or {}).get("mujoco", {})
    keys = (list(from_eval) or list(from_train) or
            ["spin_0_rad_s", "spin_5_rad_s", "spin_10_rad_s", "spin_15_rad_s", "spin_20_rad_s"])
    onnx_name = (bundle or {}).get("onnx") or (bundle or {}).get("checkpoint") or "-"
    scored = (bundle or {}).get("scored_with")
    fmt = lambda v: "-" if v is None else f"{v:.3f}"     # noqa: E731
    lines = ["# Sim2Sim difference report (Isaac/twin vs MuJoCo)", "",
             "One frozen policy on one scenario table; only the physics engine differs.  MuJoCo uses the",
             "same MJCF asset and the same PID / observation / ballistic code, so a gap is an",
             "engine-or-model gap, not two different toy models.", ""]
    if from_eval:
        lines += [f"Sources: twin and MuJoCo columns both from `{eval_json or 'eval_best_actor.json'}`",
                  f"(policy `{onnx_name}`, `scored_with` = `{json.dumps(scored, ensure_ascii=False)}`),",
                  "so the twin columns describe the *same* checkpoint the MuJoCo columns do.", ""]
    elif from_train:
        lines += [f"WARNING: no eval bundle, so the twin columns come from `{train_json}` -- the run",
                  "that produced the checkpoint -- while the MuJoCo columns come from the current ONNX.",
                  "The two may describe different policies; do not read the gap as an engine gap.", ""]
    if from_eval:
        lines += ["| scenario | twin RL | twin Delta=0 | MuJoCo RL (learned fire) | MuJoCo Delta=0 | gap |",
                  "|---|---|---|---|---|---|"]
        for key in keys:
            t, t0 = from_eval[key]["policy"], from_eval[key]["zero_delta"]
            mj = mujoco.get(key, {}).get("learned_fire", {}).get("hit_rate")
            m0 = mujoco.get(key, {}).get("delta0", {}).get("hit_rate")
            gap = "-" if (mj is None or t is None) else f"{mj - t:+.3f}"
            lines.append(f"| {key} | {fmt(t)} | {fmt(t0)} | {fmt(mj)} | {fmt(m0)} | {gap} |")
        t_vals = [from_eval[k]["policy"] for k in keys]
        t0_vals = [from_eval[k]["zero_delta"] for k in keys]
        mj_pairs = [mujoco[k]["learned_fire"]["hit_rate"] for k in keys if k in mujoco]
        lines += ["", f"Row mean (twin-only rows excluded): twin RL {np.mean(t_vals):.3f}, "
                  f"twin Delta=0 {np.mean(t0_vals):.3f}; over the {len(mj_pairs)} rows MuJoCo also",
                  f"ran, MuJoCo RL {np.mean(mj_pairs):.3f}.", ""]
    else:
        lines += ["| scenario | twin before | twin after | MuJoCo RL |", "|---|---|---|---|"]
        for key in keys:
            row = from_train.get(key, {})
            mj = mujoco.get(key, {}).get("learned_fire", {}).get("hit_rate")
            lines.append(f"| {key} | {fmt(row.get('before'))} | {fmt(row.get('after'))} | {fmt(mj)} |")
    if isaac:
        lines += ["", "Isaac Lab execution-chain acceptance (`isaac_gimbal_chain.json`):",
                  f"- torque probe: {isaac['torque_probe_acc_rad_s2']:.2f} rad/s^2 (0.5 N m)",
                  f"- constant-reference p95: yaw {isaac['constant_reference']['p95_yaw_error_deg']:.3f} deg"
                  f" / pitch {isaac['constant_reference']['p95_pitch_error_deg']:.3f} deg",
                  f"- observation: {isaac['observation_dim']}-D, finite={isaac['observation_finite']}"]
    base_ckpt = ((bundle or {}).get("checkpoint") or "").replace(chr(92), "/").split("/")[-1]
    base_src = (baselines or {}).get("checkpoint") or ""
    base_ok = bool(baselines) and base_src.replace(chr(92), "/").split("/")[-1] == base_ckpt
    if baselines and not base_ok:
        lines += ["", f"Baselines (goal 19): NOT shown -- `baselines.json` was produced with "
                  f"`{base_src or 'unknown'}`, not the delivered `{base_ckpt or 'unknown'}`.",
                  "Re-run `scripts/compare_baselines.py --checkpoint <delivered> --base_lead ring_track"
                  " --far_frac 0.25` before quoting a baseline table next to this policy."]
    if baselines and base_ok:
        has_z = all("baseline_Z_straight" in v for v in baselines["scenarios"].values())
        lines += ["", "## Baselines (goal 19, same env / same gate / same frozen point)", "",
                  ("| scenario | A: CV lead | B: ring model | Z: Delta=0 | RL |" if has_z
                   else "| scenario | A: CV lead | B: ring model | RL |"),
                  ("|---|---|---|---|---|" if has_z else "|---|---|---|---|")]
        for key, values in baselines["scenarios"].items():
            row = (f"| {key} | {values['baseline_A_constant_velocity']['hit_rate']:.3f} | "
                   f"{values['baseline_B_ring_model']['hit_rate']:.3f} | ")
            if has_z:
                row += f"{values['baseline_Z_straight']['hit_rate']:.3f} | "
            lines.append(row + f"{values['rl_policy']['hit_rate']:.3f} |")
        a_vals = [v["baseline_A_constant_velocity"]["hit_rate"] for v in baselines["scenarios"].values()]
        b_vals = [v["baseline_B_ring_model"]["hit_rate"] for v in baselines["scenarios"].values()]
        r_vals = [v["rl_policy"]["hit_rate"] for v in baselines["scenarios"].values()]
        z_vals = ([v["baseline_Z_straight"]["hit_rate"] for v in baselines["scenarios"].values()]
                  if has_z else [])
        lines += ["",
                  f"Read (generated from the JSON): scenario mean A={np.mean(a_vals):.3f}, "
                  f"B={np.mean(b_vals):.3f}"
                  + (f", Z(Delta=0)={np.mean(z_vals):.3f}" if has_z else "")
                  + f", RL={np.mean(r_vals):.3f}.",
                  "Baseline B limitation: at 10 rad/s it re-associates roughly every ~5 frames, so the",
                  "pure nearest-neighbour fit degrades towards Baseline A (a full solution needs a",
                  "rotation model with multi-hypothesis tracking, i.e. the reference EKF)."]
    if from_eval:
        mj_rows = [mujoco[k] for k in keys if k in mujoco]
        twin_head = np.mean([from_eval[k]["policy"] - from_eval[k]["zero_delta"] for k in keys])
        lines += ["", "## Conclusions (from evidence, not expectation)", "",
                  _counts_line(
                      "1. Learned fire: MuJoCo ran",
                      [v['learned_fire']['shots'] for v in mj_rows],
                      [v['learned_fire']['shots'] * v['learned_fire']['hit_rate'] for v in mj_rows],
                      "the same ONNX pooled",
                      [from_eval[k]['shots'] for k in keys],
                      [from_eval[k]['hits'] for k in keys],
                      "in the twin bundle."),
                  f"2. Row mean over the shared rows: twin RL {np.mean([from_eval[k]['policy'] for k in keys]):.3f} "
                  f"vs MuJoCo RL {np.mean([v['learned_fire']['hit_rate'] for v in mj_rows]):.3f}.",
                  f"3. Delta=0 ablation: twin mean head {twin_head:+.3f} "
                  f"(policy minus its own analytic base) -- read it before claiming the correction helps.",
                  "4. Anything below is only valid for the scenario table above; the sinusoidal and",
                  "   OOD rows live in SPIN_SINE_MUJOCO_20260924.md / robustness_report.md."]
    (REPORTS / "sim2sim_report.md").write_text(NL.join(lines) + NL, encoding="utf8")

def write_robustness_report(policy: RecurrentActorCritic, base_lead: str = "cv",
                            near_frac: float = 0.0, far_frac: float = 0.0,
                            fidelity: dict | None = None, out: Path | str | None = None) -> dict:
    sweep = ood_sweep(policy, base_lead, near_frac, far_frac, fidelity)
    payload = dict(sweep)
    # Identity, because this file is the section 23 gate input: without it the gate cannot tell whose
    # sweep it is reading, which is exactly how the gate once printed v47_s3 numbers in a v47_s5 verdict
    # (see the comment in final_verdict.py).  Recorded in the artefact, not only in the file's mtime.
    payload["scored_with"] = {"base_lead": base_lead, "near_frac": float(near_frac),
                              "far_frac": float(far_frac), "axes": sorted(sweep),
                              # which deployment-chain switches this sweep ran.  Empty = the historical
                              # world; without this a reader cannot tell the two apart, exactly like the
                              # section 22 table before it started recording the gate.
                              "fidelity": dict(fidelity or {})}
    # `out` exists because this file is the section 23 gate's input and the acceptance chain runs it once
    # per candidate: with a fixed name the *candidate's* sweep silently replaces the delivered arm's
    # evidence, and a later comparison would read two different arms from one path.  `final_verdict.py`
    # passes a tagged path; the delivered artefact keeps the default.
    json_path = Path(out) if out is not None else REPORTS / "robustness_report.json"
    json_path.parent.mkdir(parents=True, exist_ok=True)
    json_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf8")
    base = sweep["in_distribution"]["hit_rate"]
    lines = ["# OOD 鲁棒性报告（goal §23）", "",
             "训练范围之外逐项加压，看是否**渐进退化**而不是突然失控。基准=训练分布内命中率。", "",
             "| 工况 | 命中率 | 相对基准 | 射击数 |", "|---|---|---|---|"]
    for name, values in sweep.items():
        rel = values["hit_rate"] / base if base else float("nan")
        lines.append(f"| {name} | {values['hit_rate']:.3f} | {rel:.2f}× | {values['shots']:.1f} |")
    lines += ["", f"训练分布内命中率 **{base:.3f}**（同一冻结策略、确定性）。",
              "逐项对比见上表；退化幅度即为该轴的敏感度。"]
    json_path.with_suffix(".md").write_text("\n".join(lines) + "\n", encoding="utf8")
    return sweep


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", default=str(ROOT / "checkpoints" / "best_actor.pt"))
    ap.add_argument("--train_json", default="rl_train_400.json",
                    help="training run whose before/after sweep fills the twin column")
    ap.add_argument("--base_lead", default="cv", choices=("cv", "ring", "ring_track", "none"),
                    help="analytic base the policy was trained to correct (see ood_sweep)")
    ap.add_argument("--near_frac", type=float, default=0.0,
                    help="distance-bucket fraction the policy was trained with (e.g. 0.2 for v24)")
    ap.add_argument("--far_frac", type=float, default=0.0)
    ap.add_argument("--eval_json", default=None,
                    help="eval bundle whose Delta=0 ablation supplies the twin column; "
                         "defaults to eval_<checkpoint stem>.json when it exists")
    # The deployment chain the sweep should describe (see `ood_sweep`).  These are the same switches the
    # section 19/22 entries take, so one acceptance run can score one world everywhere.
    ap.add_argument("--static_gate_omega", type=float, default=None,
                    help="model the deployment regime rule (shipped: 0.5 rad/s / 0.2 s / id channel)")
    ap.add_argument("--static_gate_dwell_s", type=float, default=0.2)
    ap.add_argument("--static_gate_estimator", default="id", choices=("id", "tracker"))
    ap.add_argument("--command_period_s", type=float, nargs="+", default=None,
                    help="command-path hold period(s) in seconds -- the NUC's loop was measured at "
                         "19-20 Hz, i.e. 0.05 (docs/COMMAND_PATH_20260926.md)")
    ap.add_argument("--cmd_latency_s", type=float, nargs="+", default=None,
                    help="command transport delay(s) (ROS -> CAN -> firmware), seconds")
    ap.add_argument("--ballistic_envelope", action="store_true",
                    help="hold + disable the trigger outside ballistic/solver.py's envelope, as the "
                         "bridge does")
    ap.add_argument("--ood_out", default=None,
                    help="where the section 23 sweep goes (default evaluation/reports/"
                         "robustness_report.json, which is the delivered artefact's path).  The acceptance "
                         "chain passes a tagged path so a candidate cannot overwrite the delivered arm's "
                         "evidence")
    args = ap.parse_args(argv)
    fidelity: dict = {}
    if args.static_gate_omega is not None:
        fidelity.update(static_gate_omega=float(args.static_gate_omega),
                        static_gate_dwell_s=float(args.static_gate_dwell_s),
                        static_gate_estimator=str(args.static_gate_estimator))
    if args.command_period_s:
        values = [float(v) for v in args.command_period_s]
        fidelity["command_period_s"] = (values[0], values[-1]) if len(values) > 1 else (values[0],) * 2
    if args.cmd_latency_s:
        values = [float(v) for v in args.cmd_latency_s]
        fidelity["cmd_latency_s"] = (values[0], values[-1]) if len(values) > 1 else (values[0],) * 2
    if args.ballistic_envelope:
        fidelity["ballistic_envelope"] = True
    policy = load_policy(Path(args.checkpoint))
    eval_json = args.eval_json or f"eval_{Path(args.checkpoint).stem}.json"
    if not (REPORTS / eval_json).exists():
        print(f"[report] no {eval_json}; falling back to the training log for the twin column")
        eval_json = None
    write_sim2sim_report(args.train_json, eval_json)
    sweep = write_robustness_report(policy, args.base_lead, args.near_frac, args.far_frac, fidelity,
                                    out=args.ood_out)
    if fidelity:
        print(f"[report] deployment fidelity: {fidelity}")
    for name, values in sweep.items():
        print(f"[report] {name:22s} hit={values['hit_rate']:.3f} shots={values['shots']:.1f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
