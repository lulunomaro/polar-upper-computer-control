"""Goal §23: the OOD budget gate must flag collapse and tolerate graceful degradation."""

from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from check_ood_budget import axis_names, evaluate_budget  # noqa: E402
from common.config import load_config  # noqa: E402

REPORTS = ROOT / "evaluation" / "reports"


class OodBudgetTests(unittest.TestCase):
    def test_axes_outside_budget_are_flagged_and_sorted_worst_first(self):
        sweep = {
            "in_distribution": {"hit_rate": 0.5, "shots": 20.0},
            "graceful": {"hit_rate": 0.45, "shots": 20.0},
            "collapsed": {"hit_rate": 0.1, "shots": 20.0},
        }
        rows = evaluate_budget(sweep, 0.35)
        self.assertEqual([r["axis"] for r in rows], ["collapsed", "graceful"])
        by_axis = {r["axis"]: r for r in rows}
        self.assertFalse(by_axis["collapsed"]["within_budget"])
        self.assertTrue(by_axis["graceful"]["within_budget"])
        self.assertAlmostEqual(by_axis["collapsed"]["relative_drop"], 0.8, places=6)

    def test_higher_than_baseline_is_not_a_drop(self):
        sweep = {"in_distribution": {"hit_rate": 0.2}, "better": {"hit_rate": 0.4}}
        rows = evaluate_budget(sweep, 0.35)
        self.assertEqual(rows[0]["relative_drop"], 0.0)
        self.assertTrue(rows[0]["within_budget"])

    def test_missing_baseline_is_an_error(self):
        with self.assertRaises(KeyError):
            evaluate_budget({"foo": {"hit_rate": 0.1}}, 0.35)

    def test_report_metadata_is_not_read_as_an_axis(self):
        """The gate died on its own input once identity was added next to the numbers.

        Measured 2026-09-25: ``robustness_report.json`` grew a ``scored_with`` block, the gate read it
        as an axis, and ``check_ood_budget.py`` exited with KeyError instead of a verdict.  Every test
        here passed, because every test built its own sweep dict without metadata.
        """

        sweep = {
            "in_distribution": {"hit_rate": 0.5},
            "omega_25": {"hit_rate": 0.4},
            "scored_with": {"base_lead": "ring_track", "near_frac": 0.0, "far_frac": 0.25,
                            "axes": ["in_distribution", "omega_25"]},
        }
        rows = evaluate_budget(sweep, 0.35)
        self.assertEqual([r["axis"] for r in rows], ["omega_25"])
        self.assertEqual(axis_names(sweep), ["in_distribution", "omega_25"])

    def test_the_committed_report_runs_through_the_gate(self):
        """The gate has to work on the artefact it is pointed at, not only on fixtures."""

        report = json.loads((REPORTS / "robustness_report.json").read_text(encoding="utf8"))
        names = axis_names(report)
        measured = [k for k, v in report.items() if isinstance(v, dict) and "hit_rate" in v]
        self.assertEqual(sorted(names), sorted(measured),
                         "scored_with.axes must name exactly the axes the report measured")
        rows = evaluate_budget(report, 0.35)
        self.assertEqual(len(rows), len(names) - 1)
        for row in rows:
            self.assertIsInstance(row["hit_rate"], float)
        worst = rows[0]
        self.assertLessEqual(worst["relative_drop"], 0.35 + 1e-9,
                             f"current delivery is out of budget on {worst['axis']}")

    def test_the_conformance_index_agrees_with_the_gate(self):
        """Measured 2026-09-25: the index's §23 *row* said "达标 9/9" while its own narrative under it
        still said "交付件 8/9" (a v38-era number).  One document, two verdicts, neither of them
        checked against the gate.  This pins the row's status cell to the gate's actual verdict and
        refuses the specific stale sentence that survived the correction.
        """

        doc = (ROOT / "docs" / "GOAL_CONFORMANCE.md").read_text(encoding="utf8")
        row = next(line for line in doc.splitlines() if line.startswith("| §23 "))
        status = row.split("|")[3]
        report = json.loads((REPORTS / "robustness_report.json").read_text(encoding="utf8"))
        budget = float(load_config("curriculum")["progression"]["ood_degradation_budget"])
        rows = evaluate_budget(report, budget)
        within = all(r["within_budget"] for r in rows)
        if within:
            self.assertIn("达标", status)
            self.assertNotIn("未达标", status)
            self.assertNotIn("交付件 8/9", doc,
                             "the narrative still carries the pre-fix OOD verdict")
        else:
            self.assertIn("未达标", status)
            self.assertIn("交付件 8/9", doc)


if __name__ == "__main__":
    unittest.main()
