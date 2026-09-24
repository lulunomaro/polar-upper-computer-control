"""Goal section 22 gate: every comparable row's twin-vs-MuJoCo gap must be inside the budget.

    python scripts/check_sim2sim_gap.py

The budget is *configured*: ``configs/evaluation.yaml`` has carried
``acceptance.sim2sim_gap_max`` (0.15 of hit rate) next to ``graded_degradation`` since it was written
and nothing read it, so the twelve-row table was being judged by whatever threshold a reader assumed --
this session quoted 0.07 and 0.10 at different times, which changes the verdict (only
``Spin + move`` is over 0.15; ``Translation`` at -0.149 is 0.001 inside it).  Reads the table
``sim2sim_acceptance_table.py`` writes and exits non-zero when a row is out, so the acceptance step
cannot quietly use a friendlier number.

Rows with no MuJoCo counterpart (the twin-only inertia row) are reported as skipped rather than counted
as failures.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.config import load_config      # noqa: E402


def gap_rows(table: dict, budget: float) -> list[dict]:
    """One row per comparable scenario, worst first."""

    rows = []
    for name, values in table.items():
        if not isinstance(values, dict):
            continue
        twin = values.get("twin_hit")
        mujoco = values.get("mujoco_hit")
        if twin is None and mujoco is None:
            # a metadata block such as ``scored_with``, not a scenario row.  The OOD gate read its own
            # metadata as an axis and died with KeyError on 2026-09-25; this is the same shape.
            continue
        if twin is None or mujoco is None:
            rows.append({"row": name, "twin": twin, "mujoco": mujoco, "gap": None,
                         "within_budget": None})
            continue
        gap = float(twin) - float(mujoco)
        rows.append({"row": name, "twin": float(twin), "mujoco": float(mujoco), "gap": gap,
                     "within_budget": abs(gap) <= float(budget) + 1e-9})
    rows.sort(key=lambda r: (r["within_budget"] is None, -(abs(r["gap"]) if r["gap"] else 0.0)))
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--table", default=str(ROOT / "evaluation" / "reports"
                                           / "sim2sim_acceptance_best_actor.json"))
    ap.add_argument("--budget", type=float, default=None,
                    help="override configs/evaluation.yaml acceptance.sim2sim_gap_max")
    args = ap.parse_args(argv)
    path = Path(args.table)
    if not path.exists():
        print(f"[gap] missing {path}; run scripts/sim2sim_acceptance_table.py first")
        return 2
    table = json.loads(path.read_text(encoding="utf8"))
    budget = (args.budget if args.budget is not None
              else float(load_config("evaluation")["acceptance"]["sim2sim_gap_max"]))
    rows = gap_rows(table, budget)
    comparable = [r for r in rows if r["gap"] is not None]
    skipped = [r["row"] for r in rows if r["gap"] is None]
    print(f"[gap] table={path.name} budget=|twin - mujoco| <= {budget:.3f} "
          f"({len(comparable)} comparable rows)")
    for row in comparable:
        print(f"{row['row']:24s} twin={row['twin']:6.3f} mujoco={row['mujoco']:6.3f} "
              f"gap={row['gap']:+7.3f}  {'ok' if row['within_budget'] else 'OUT OF BUDGET'}")
    if skipped:
        print(f"[gap] not comparable (no MuJoCo counterpart): {', '.join(skipped)}")
    bad = [r for r in comparable if not r["within_budget"]]
    if bad:
        print("[gap] " + ", ".join(f"{r['row']} ({r['gap']:+.3f})" for r in bad)
              + " outside the budget")
        return 1
    print("[gap] every comparable row inside the budget")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
