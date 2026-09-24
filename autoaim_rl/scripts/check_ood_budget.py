"""Goal §23 gate: every OOD axis must degrade *gracefully*, not collapse.

    python scripts/check_ood_budget.py

Reads the OOD sweep (``evaluation/reports/robustness_report.json``) and the budget from
``configs/curriculum.yaml`` (``progression.ood_degradation_budget``, currently 0.35 = at most a 35%
relative drop against in-distribution).  Exits non-zero when an axis is outside budget, so the
acceptance step cannot silently ignore a collapsed axis.  This is a *report gate*, not an assertion
that the current policy passes -- the numbers it prints are whatever was measured.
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


def axis_names(sweep: dict, baseline_key: str = "in_distribution") -> list[str]:
    """The keys that are *measured axes*, in report order.

    The report carries metadata next to the axes: ``scored_with`` records which base and which
    distance buckets produced the numbers.  Reading the top level blindly made the gate try to treat
    that metadata as an axis and die with ``KeyError: 'hit_rate'`` -- measured 2026-09-25, the gate
    had been dead since the identity field landed, and nothing noticed because every test built its
    own sweep dict instead of loading the committed report.  ``scored_with.axes`` is the report's own
    statement of what it measured, so prefer it and verify it against the measured keys.
    """

    scored = sweep.get("scored_with")
    declared = scored.get("axes") if isinstance(scored, dict) else None
    if declared:
        names = [str(name) for name in declared]
        missing = [name for name in names if name not in sweep]
        if missing:
            raise KeyError(f"scored_with.axes claims {missing}, which the report does not measure")
    else:
        names = [name for name, value in sweep.items()
                 if isinstance(value, dict) and "hit_rate" in value]
    if baseline_key not in names:
        raise KeyError(f"sweep has no {baseline_key!r} baseline")
    return names


def evaluate_budget(sweep: dict, budget: float, baseline_key: str = "in_distribution") -> list[dict]:
    """Return one row per OOD axis with its relative degradation and verdict."""

    names = axis_names(sweep, baseline_key)
    base = float(sweep[baseline_key]["hit_rate"])
    rows: list[dict] = []
    for name in names:
        if name == baseline_key:
            continue
        values = sweep[name]
        rate = float(values["hit_rate"])
        drop = 0.0 if base <= 0.0 else max(0.0, (base - rate) / base)
        rows.append({"axis": name, "hit_rate": rate, "relative_drop": drop,
                     "within_budget": drop <= float(budget) + 1e-9,
                     "shots": float(values.get("shots", 0.0))})
    rows.sort(key=lambda r: r["relative_drop"], reverse=True)
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--report", default=str(ROOT / "evaluation" / "reports"
                                           / "robustness_report.json"))
    ap.add_argument("--budget", type=float, default=None,
                    help="override the configured relative-degradation budget")
    args = ap.parse_args(argv)
    path = Path(args.report)
    if not path.exists():
        print(f"[ood] missing {path}; run scripts/make_reports.py first")
        return 2
    sweep = json.loads(path.read_text(encoding="utf8"))
    budget = (args.budget if args.budget is not None
              else float(load_config("curriculum")["progression"]["ood_degradation_budget"]))
    rows = evaluate_budget(sweep, budget)
    base = float(sweep["in_distribution"]["hit_rate"])
    scored = sweep.get("scored_with")
    if isinstance(scored, dict):
        print(f"[ood] scored_with base_lead={scored.get('base_lead')} "
              f"near/far={scored.get('near_frac')}/{scored.get('far_frac')}")
    print(f"[ood] in-distribution hit={base:.3f}  budget=relative drop <= {budget:.0%}")
    print(f"{'axis':24s} {'hit':>6s} {'drop':>7s}  verdict")
    for row in rows:
        print(f"{row['axis']:24s} {row['hit_rate']:6.3f} {row['relative_drop']:7.1%}  "
              f"{'ok' if row['within_budget'] else 'OUT OF BUDGET'}")
    bad = [r for r in rows if not r["within_budget"]]
    if bad:
        print(f"[ood] {len(bad)} axis(es) outside budget: "
              + ", ".join(f"{r['axis']} ({r['relative_drop']:.0%})" for r in bad))
        return 1
    print("[ood] all axes within budget")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
