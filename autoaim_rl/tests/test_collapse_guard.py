"""The training run's self-diagnosis (goal §32: a stage is not "done" because it ran).

Three runs in this workstream finished with a policy that was dead in the other engine or outright
broken (v38_s11's zero-shot MuJoCo fire, v43_s11 at 2.32 hits/episode, v44_s11 at 8.41 against a 27.21
reference) while their training reward looked normal.  `--health_check` measures the Δ≡0 reference on
the same base after training and records whether the policy fell below a fraction of it; these tests
pin the decision rule and the reference measurement.
"""

from __future__ import annotations

import sys
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from train_recurrent_ppo import analytic_base_hits, collapse_suspected  # noqa: E402


class CollapseRuleTest(unittest.TestCase):
    def test_the_three_dead_runs_would_have_been_flagged(self):
        # measured hits per episode against the same 27.21 reference
        self.assertTrue(collapse_suspected(2.32, 27.21))     # v43_s11
        self.assertTrue(collapse_suspected(8.41, 27.21))     # v44_s11
        self.assertTrue(collapse_suspected(0.0, 27.21))      # a policy that never hits

    def test_healthy_runs_are_not_flagged(self):
        self.assertFalse(collapse_suspected(28.40, 27.21))   # v44_s7
        self.assertFalse(collapse_suspected(26.67, 27.21))   # the incumbent
        self.assertFalse(collapse_suspected(10.20, 11.40))   # v40_s11 in its own distribution

    def test_zero_reference_cannot_flag_anything(self):
        self.assertFalse(collapse_suspected(0.0, 0.0))

    def test_floor_is_a_parameter(self):
        self.assertFalse(collapse_suspected(8.41, 27.21, floor=0.30))
        self.assertTrue(collapse_suspected(8.41, 27.21, floor=0.40))


class ReferenceMeasurementTest(unittest.TestCase):
    def test_analytic_base_scores_hits_on_a_static_target(self):
        hits = analytic_base_hits("ring_track", spins=(0.0,), steps=40, num_envs=32, seed=13)
        self.assertGreater(hits, 0.0)
        self.assertLessEqual(hits, 32.0)          # hits per episode cannot exceed the env count


if __name__ == "__main__":
    unittest.main()
