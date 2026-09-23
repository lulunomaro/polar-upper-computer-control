"""Goal §23: the OOD budget gate must flag collapse and tolerate graceful degradation."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from check_ood_budget import evaluate_budget  # noqa: E402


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


if __name__ == "__main__":
    unittest.main()
