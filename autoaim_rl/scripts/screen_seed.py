"""Screen one freshly trained seed the way this workstream has learned it must be screened.

The protocol exists because twin-only selection mis-picks: of the six best twin arms measured on
2026-09-24, **three were unusable in MuJoCo** (`MUJOCO_SCREEN_20260924.md`), and a MuJoCo-only screen is
too coarse to rank close candidates.  A seed is therefore kept only if it passes all three:

1. **twin strict eval** (3 eval seeds x 128 envs x 200 steps) -- the score, plus the head contribution;
2. **goal-23 gate** in the arm's own distribution -- every stress axis inside the 35 % budget;
3. **MuJoCo rows** (0/10/20 rad/s, 3 seeds x 6 s) -- it has to actually hit in the independent engine.

    python scripts/screen_seed.py --checkpoint checkpoints/best_actor_v54_delivered_s13.pt \
        --base-lead ring_track --far-frac 0.25

It exports the ONNX if needed, runs the three steps as subprocesses (so each uses the same CLI a human
would), appends a row to `evaluation/reports/SEED_SCREEN.md`, and prints a KEEP/DROP verdict.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PY = str(Path(sys.executable))


def run(cmd: list[str], allow_failure: bool = False) -> str:
    result = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    if result.returncode != 0 and not allow_failure:
        raise RuntimeError(f"{' '.join(cmd)} failed ({result.returncode}):\n{result.stdout}\n{result.stderr}")
    return result.stdout


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--base-lead", default="ring_track")
    ap.add_argument("--far-frac", type=float, default=0.25)
    ap.add_argument("--min-twin-hits", type=float, default=24.0,
                    help="twin hits/episode below which a seed is dropped outright")
    ap.add_argument("--min-mujoco-hit", type=float, default=0.05,
                    help="a seed that cannot clear this in *any* MuJoCo row is dropped (dead engine)")
    args = ap.parse_args(argv)
    stem = Path(args.checkpoint).stem.replace("best_actor_", "").replace("best_actor", "delivered")
    onnx = ROOT / "exports" / f"actor_{stem}.onnx"
    if not onnx.exists():
        run([PY, "scripts/export_actor.py", "--checkpoint", args.checkpoint, "--out", str(onnx)])
    report_dir = ROOT / "evaluation" / "reports"
    twin_json = report_dir / f"screen_twin_{stem}.json"
    run([PY, "scripts/eval_checkpoint.py", "--checkpoint", args.checkpoint, "--base_lead", args.base_lead,
         "--far_frac", str(args.far_frac), "--skip_mujoco", "--out", str(twin_json)])
    twin = json.loads(twin_json.read_text(encoding="utf8"))
    twin_hits = float(sum(row["policy"]["hits_per_episode"] for row in twin["strict"].values()))
    ref_hits = float(sum(row["E_env_base"]["hits_per_episode"] for row in twin["strict"].values()))
    run([PY, "scripts/make_reports.py", "--checkpoint", args.checkpoint, "--base_lead", args.base_lead,
         "--far_frac", str(args.far_frac)])
    # the gate exits 1 when an axis is out of budget -- that is a *verdict*, not a crash, so the text is
    # what matters (a seed that fails the gate is a DROP, and the tool must say so rather than die)
    gate_out = run([PY, "scripts/check_ood_budget.py"], allow_failure=True)
    gate_ok = "all axes within budget" in gate_out
    gate_copy = report_dir / f"screen_gate_{stem}.json"
    gate_copy.write_text((report_dir / "robustness_report.json").read_text(encoding="utf8"),
                         encoding="utf8")
    mujoco_json = report_dir / f"screen_mujoco_{stem}.json"
    run([PY, "scripts/eval_ensemble_mujoco.py", "--onnx", str(onnx), "--base_lead", args.base_lead,
         "--out", str(mujoco_json)])
    mujoco = json.loads(mujoco_json.read_text(encoding="utf8"))
    rows = {k: v["members"][0] for k, v in mujoco["rows"].items()}
    mujoco_best = float(max(rows.values()))
    keep = (twin_hits >= args.min_twin_hits) and gate_ok and (mujoco_best >= args.min_mujoco_hit)
    header = ("| seed | twin hits/ep | head | gate | MuJoCo 0 / 10 / 20 | verdict |\n"
              "|---|---|---|---|---|---|\n")
    table = report_dir / "SEED_SCREEN.md"
    if not table.exists():
        table.write_text("# Seed screen (twin + goal-23 gate + MuJoCo)\n\n" + header, encoding="utf8")
    elif header.splitlines()[0] not in table.read_text(encoding="utf8"):
        with table.open("a", encoding="utf8") as handle:
            handle.write(header)
    row = (f"| `{stem}` | {twin_hits:.2f} | {twin_hits - ref_hits:+.2f} | "
           f"{'9/9' if gate_ok else 'fail'} | "
           + " / ".join(f"{rows[k]:.3f}" for k in sorted(rows)) + f" | **{'KEEP' if keep else 'DROP'}** |\n")
    with table.open("a", encoding="utf8") as handle:
        handle.write(row)
    print(f"[screen] {stem}: twin {twin_hits:.2f} hits/ep (head {twin_hits - ref_hits:+.2f}), "
          f"gate {'9/9' if gate_ok else 'FAIL'}, MuJoCo " +
          " / ".join(f"{rows[k]:.3f}" for k in sorted(rows)) +
          f" -> {'KEEP' if keep else 'DROP'}")
    print(f"[screen] appended to {table}")
    return 0 if keep else 1


if __name__ == "__main__":
    raise SystemExit(main())
