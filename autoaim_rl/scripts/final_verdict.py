"""One command that produces the whole acceptance bundle for a checkpoint.

    python scripts/final_verdict.py --checkpoint checkpoints/best_actor_v24_dist_s7.pt \
        --onnx exports/actor_v24_dist_s7.onnx --base_lead ring --near_frac 0.2 --far_frac 0.2

Runs, in order:

1. ``eval_checkpoint.py``      -- goal 19 comparison (A/B/Z/E/policy + policy with delta forced to 0)
2. ``oracle_ceiling.py``       -- privileged-aim ceiling for the same scenarios
3. ``check_ood_budget.py``     -- goal 23 gate over the robustness sweep
4. ``sim2sim_acceptance_table.py`` -- goal 22's 12-row twin vs MuJoCo table

and concatenates them into ``evaluation/reports/FINAL_VERDICT.md``.  Every number in the verdict file
came out of one of those scripts; nothing is copied by hand.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
PY = sys.executable


def run(cmd: list[str]) -> str:
    proc = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, encoding="utf-8",
                          errors="replace")
    return (proc.stdout or "") + (("\n[stderr]\n" + proc.stderr) if proc.returncode else "")


def ood_report_path(tag: str) -> str:
    """Where section 23's sweep goes for this checkpoint.

    The delivered arm owns the default path (`robustness_report.json`) -- it is the artefact the committed
    gate and docs quote -- while any other candidate gets a tagged file, so scoring a retrain cannot silently
    replace the delivered evidence with the candidate's numbers in the same path.
    """

    return ("evaluation/reports/robustness_report.json" if tag == "best_actor"
            else f"evaluation/reports/robustness_{tag}.json")


def real_conditions_path(tag: str) -> str:
    """Where the measured-real-conditions table goes for this checkpoint (tagged for candidates).

    The delivered arm's committed copy is `real_conditions_best_actor_chain.json`; a candidate gets its own
    file for the same reason the OOD sweep does -- one path, one arm.
    """

    return ("evaluation/reports/real_conditions_best_actor_chain.json" if tag == "best_actor"
            else f"evaluation/reports/real_conditions_{tag}.json")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--onnx", required=True)
    ap.add_argument("--base_lead", default="ring", choices=("cv", "ring", "ring_track", "none"))
    ap.add_argument("--near_frac", type=float, default=0.0)
    ap.add_argument("--far_frac", type=float, default=0.0)
    ap.add_argument("--mujoco_seconds", type=float, default=6.0)
    ap.add_argument("--mujoco_distance_mix", action="store_true",
                    help="forward the twin's range mix to the eval bundle's MuJoCo block")
    ap.add_argument("--skip_sim2sim", action="store_true")
    ap.add_argument("--twin_on_grid", action="store_true",
                    help="forward --twin_on-grid/--twin_on_grid to the section 19 bundle and the section 22 "
                         "table: score the twin at the same distances as the MuJoCo columns, so both sides "
                         "of each comparison describe one scenario")
    ap.add_argument("--distance_mix", action="store_true",
                    help="forward --distance-mix to the section 22 table: score MuJoCo over the twin's "
                         "own range mix instead of a single distance")
    # The deployment regime rule lives in configs/deployment.yaml, so an acceptance run has to score it --
    # both columns and both bundles -- or the verdict describes a chain the robot does not run.
    ap.add_argument("--static_gate_omega", type=float, default=None,
                    help="score with the deployment regime rule on (shipped: 0.5 rad/s, 0.2 s dwell, id "
                         "channel); unset scores the pre-2026-09-26 world")
    ap.add_argument("--static_gate_dwell_s", type=float, default=0.2)
    ap.add_argument("--gate_estimator", default="id", choices=("id", "naive"))
    # The rest of the deployment chain, for the entries that can score it (the section 19 bundle and the
    # section 23 sweep).  The section 22 table scores the policy plus the regime gate only.
    ap.add_argument("--ring_track_capture_t", action="store_true",
                    help="anchor the tracker's coast at the exposure time (the *bridge's* default is the "
                         "arrival anchor, so leave this off unless the robot is changed to match)")
    ap.add_argument("--command_period_s", type=float, nargs="+", default=None,
                    help="command-path hold period(s) in seconds (measured NUC loop: 0.05)")
    ap.add_argument("--cmd_latency_s", type=float, nargs="+", default=None,
                    help="command transport delay(s), seconds")
    ap.add_argument("--ballistic_envelope", action="store_true",
                    help="hold + disable the trigger outside the solver's envelope, as the bridge does")
    args = ap.parse_args(argv)
    gate_eval = ([] if args.static_gate_omega is None else
                 ["--static_gate_omega", str(args.static_gate_omega),
                  "--static_gate_dwell_s", str(args.static_gate_dwell_s),
                  "--static_gate_estimator", "id" if args.gate_estimator == "id" else "tracker"])
    gate_table = ([] if args.static_gate_omega is None else
                  ["--static_gate_omega", str(args.static_gate_omega),
                   "--static_gate_dwell_s", str(args.static_gate_dwell_s),
                   "--gate_estimator", args.gate_estimator])
    # `make_reports.py` spells the channel `--static_gate_estimator` (id/tracker) rather than the table's
    # `--gate_estimator` (id/naive); passing the table's spelling here would make argparse reject the run.
    gate_reports = ([] if args.static_gate_omega is None else
                    ["--static_gate_omega", str(args.static_gate_omega),
                     "--static_gate_dwell_s", str(args.static_gate_dwell_s),
                     "--static_gate_estimator", "id" if args.gate_estimator == "id" else "tracker"])
    chain = []
    if args.ring_track_capture_t:
        chain.append("--ring_track_capture_t")
    if args.command_period_s:
        chain += ["--command_period_s", *[str(v) for v in args.command_period_s]]
    if args.cmd_latency_s:
        chain += ["--cmd_latency_s", *[str(v) for v in args.cmd_latency_s]]
    if args.ballistic_envelope:
        chain.append("--ballistic_envelope")
    tag = Path(args.checkpoint).stem
    parts = [f"# FINAL VERDICT -- {tag}", "",
             f"checkpoint `{args.checkpoint}`, onnx `{args.onnx}`, base_lead `{args.base_lead}`, "
             f"distance buckets {args.near_frac}/{args.far_frac}.", ""]
    parts += ["## 1. Goal 19 / 22 comparison (3 eval seeds x 128 envs x 200 steps)", "```",
              run([PY, "scripts/eval_checkpoint.py", "--checkpoint", args.checkpoint,
                   "--onnx", args.onnx, "--base_lead", args.base_lead,
                   "--near_frac", str(args.near_frac), "--far_frac", str(args.far_frac),
                   *(["--mujoco_distance_mix"] if args.mujoco_distance_mix else []),
                   *(["--twin_on_grid"] if args.twin_on_grid else []),
                   *gate_eval,
                   *chain,
                   "--out", f"evaluation/reports/eval_{tag}.json"]).strip(), "```", ""]
    parts += ["## 2. Privileged-aim ceiling (analysis only)", "```",
              run([PY, "scripts/oracle_ceiling.py", "--checkpoint", args.checkpoint,
                   "--base_lead", args.base_lead,
                   "--near_frac", str(args.near_frac), "--far_frac", str(args.far_frac),
                   "--out", f"evaluation/reports/oracle_{tag}.json"]).strip(), "```", ""]
    # Regenerate the sweep for *this* checkpoint first.  The gate reads
    # evaluation/reports/robustness_report.json, and until 2026-09-24 the verdict took whatever report
    # happened to be on disk -- the v47_s5 verdict printed v47_s3's numbers (-46.3 % instead of
    # -19.9 %) because make_reports.py had last been run for the other arm.  Judging an artefact means
    # measuring that artefact (the same rule that fixed the eval bundle and the MuJoCo table).
    parts += ["## 3. Goal 23 OOD gate", "```",
              run([PY, "scripts/make_reports.py", "--checkpoint", args.checkpoint,
                   "--base_lead", args.base_lead, "--near_frac", str(args.near_frac),
                   "--far_frac", str(args.far_frac),
                   "--ood_out", ood_report_path(tag),
                   *gate_reports, *chain]).strip(),
              run([PY, "scripts/check_ood_budget.py", "--report", ood_report_path(tag)]).strip(),
              "```", ""]
    if not args.skip_sim2sim:
        parts += ["## 4. Goal 22 twelve-row twin vs MuJoCo table", "```",
                  run([PY, "scripts/sim2sim_acceptance_table.py", "--checkpoint", args.checkpoint,
                       "--onnx", args.onnx, "--base_lead", args.base_lead,
                       "--near_frac", str(args.near_frac),
                       "--far_frac", str(args.far_frac),
                       "--mujoco_seconds", str(args.mujoco_seconds),
                       *(["--distance-mix"] if args.distance_mix else []),
                       *(["--twin-on-grid"] if args.twin_on_grid else []),
                       *gate_table,
                       "--out", f"evaluation/reports/sim2sim_acceptance_{tag}.md"]).strip(),
                  "```", ""]
    # 5. The measured-real-conditions table: the closest offline prediction of the field, scored inside the
    # same chain.  It is what a reader needs before a robot session, and it used to be a script someone had
    # to remember to run.
    parts += ["## 5. Measured real conditions (camera latency, usable rate, outages, false targets)",
              "```",
              run([PY, "scripts/eval_real_conditions.py", "--checkpoint", args.checkpoint,
                   "--base_lead", args.base_lead, *gate_table, *chain,
                   "--out", real_conditions_path(tag)]).strip(), "```", ""]
    out = ROOT / "evaluation" / "reports" / "FINAL_VERDICT.md"
    out.write_text("\n".join(parts), encoding="utf8")
    print(f"[verdict] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
