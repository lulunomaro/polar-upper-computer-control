"""Goal §16: the curriculum promotes on the success criterion, and the log says which rule fired.

The 2026-09-23 v34 run promoted stages 6 and 7 with ``gate 0.278 vs 0.42`` -- the per-stage
iteration cap ("valve") did the promoting, which is exactly the fixed-step promotion §16 forbids
("不要只使用固定训练步数作为升级标准").  These tests pin the decision function so that a forced
promotion can never be mistaken for a cleared gate again, and so ``--stage_cap 0`` really makes a
run threshold-only.
"""

from __future__ import annotations

import sys
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from train_recurrent_ppo import (  # noqa: E402
    curriculum_ladder,
    dr_ladder,
    should_advance_stage,
)


class CurriculumAdvanceTest(unittest.TestCase):
    def test_gate_cleared_promotes_by_gate(self):
        self.assertEqual(should_advance_stage(0.62, 0.60, 20, 60), (True, "gate"))

    def test_equal_to_threshold_counts_as_cleared(self):
        self.assertEqual(should_advance_stage(0.60, 0.60, 20, 60), (True, "gate"))

    def test_valve_promotes_and_is_labelled(self):
        # the measured v34 case: gate 0.278 against a 0.42 threshold after 60 iterations in-stage
        self.assertEqual(should_advance_stage(0.278, 0.42, 60, 60), (True, "valve"))

    def test_holds_before_the_valve_expires(self):
        self.assertEqual(should_advance_stage(0.278, 0.42, 40, 60), (False, "hold"))

    def test_zero_cap_is_threshold_only(self):
        # no step count may ever promote a stage once the valve is disabled
        self.assertEqual(should_advance_stage(0.278, 0.42, 10_000, 0), (False, "hold"))
        self.assertEqual(should_advance_stage(0.90, 0.42, 10_000, 0), (True, "gate"))

    def test_negative_cap_is_threshold_only(self):
        self.assertEqual(should_advance_stage(0.10, 0.90, 500, -1), (False, "hold"))

    def test_ladder_matches_the_config_shape(self):
        ladder = curriculum_ladder()
        dr = dr_ladder()
        self.assertEqual(len(ladder), len(dr))
        self.assertGreaterEqual(len(ladder), 6)
        self.assertTrue(all(0.0 <= threshold <= 1.0 for _spin, threshold in ladder))
        spins = [spin for spin, _threshold in ladder]
        self.assertEqual(spins, sorted(spins))
        self.assertLess(spins[0], spins[-1])


if __name__ == "__main__":
    unittest.main()
