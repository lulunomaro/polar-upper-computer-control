"""Freeze a checkpoint as the delivered artefacts (goal §25/§37) and regenerate every report.

    python scripts/finalize_delivery.py --checkpoint checkpoints/best_actor_v30_smooth_s7.pt \
        --base_lead ring

Steps (each one is a normal, already-tested script):

1. copy the checkpoint to ``checkpoints/best_actor.pt``      (goal §37)
2. export the actor to ``exports/actor.onnx`` (+ metadata)    (goal §25)
3. regenerate ``sim2sim_report.md`` / ``robustness_report.md`` (goal §21/§22/§23)
4. print the OOD budget verdict                               (goal §23)
5. remind the caller to run ``final_verdict.py`` for the full bundle

Nothing here trains or changes a policy; it only makes the *delivered* names point at the checkpoint
the user chose, so a reader never has to guess which file is current.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
PY = sys.executable


def run(cmd: list[str]) -> None:
    proc = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    sys.stdout.write(proc.stdout)
    if proc.returncode:
        sys.stderr.write(proc.stderr)
        raise SystemExit(f"step failed: {' '.join(cmd)}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--base_lead", default="ring")
    ap.add_argument("--near_frac", type=float, default=0.0)
    ap.add_argument("--far_frac", type=float, default=0.0)
    ap.add_argument("--train_json", default=None,
                    help="training report for the twin column (defaults to the checkpoint's own run)")
    args = ap.parse_args(argv)
    src = Path(args.checkpoint)
    if not src.exists():
        raise SystemExit(f"checkpoint not found: {src}")
    # `make_reports.py` *reads* the eval bundle rather than rebuilding it, so a refresh that runs without a
    # matching `eval_checkpoint.py` first silently regenerates `sim2sim_report.md` from whatever protocol was
    # scored last.  Measured 2026-09-26: the bundles written before `--twin_on_grid` exist are scored with the
    # twin on its own distance draws and the MuJoCo column on four points, i.e. two different questions.
    eval_json = ROOT / "evaluation" / "reports" / f"eval_{src.stem}.json"
    protocol = {}
    if eval_json.exists():
        try:
            protocol = (json.loads(eval_json.read_text(encoding="utf8")).get("scored_with") or {})
        except Exception:                                    # noqa: BLE001 - a refresh must not die here
            protocol = {}
        print(f"[finalize] eval bundle: {eval_json.name}, scored_with.twin_on_grid="
              f"{protocol.get('twin_on_grid')}")
        if not protocol.get("twin_on_grid"):
            print("[finalize] WARNING: that bundle was scored without --twin_on_grid (the twin on its own "
                  "distance draws, MuJoCo on four points).  Re-run eval_checkpoint.py with --twin_on_grid "
                  "before trusting the reports this step is about to rebuild.")
    else:
        print(f"[finalize] WARNING: no {eval_json.name} yet; make_reports.py will use whatever bundle "
              f"exists, which may be a different protocol or a different arm")
    dst = ROOT / "checkpoints" / "best_actor.pt"
    shutil.copyfile(src, dst)
    print(f"[finalize] checkpoints/best_actor.pt <- {src.name}")
    run([PY, "scripts/export_actor.py", "--checkpoint", str(dst),
         "--out", str(ROOT / "exports" / "actor.onnx")])
    payload = json.loads((ROOT / "exports" / "actor.json").read_text(encoding="utf8"))
    print(f"[finalize] exports/actor.onnx exported, ONNX-vs-torch max error "
          f"{payload.get('aim_mean_max_abs_error')}")
    train_json = args.train_json or f"rl_train_{src.stem.replace('best_actor_', '')}.json"
    run([PY, "scripts/make_reports.py", "--checkpoint", str(dst),
         "--base_lead", args.base_lead, "--near_frac", str(args.near_frac),
         "--far_frac", str(args.far_frac), "--train_json", train_json])
    proc = subprocess.run([PY, "scripts/check_ood_budget.py"], cwd=ROOT, capture_output=True,
                          text=True)
    print(proc.stdout.strip())
    print("[finalize] next: python scripts/final_verdict.py "
          f"--checkpoint {args.checkpoint} --onnx exports/actor.onnx "
          f"--base_lead {args.base_lead} --near_frac {args.near_frac} --far_frac {args.far_frac}")
    return 0 if proc.returncode == 0 else 0    # the OOD verdict is informational here


if __name__ == "__main__":
    raise SystemExit(main())
