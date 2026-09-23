"""TASK 13 acceptance: the whole chain runs (goal §39) and is scored independently (§15).

The assertions are deliberately about the *interfaces and the harness*, not about a flattering
score: the dummy policy is Baseline A (constant-velocity prediction), and a 6 rad/s spinning
target is known to defeat constant-velocity prediction -- the goal says so itself, and reproducing
that limit here is the point of having the harness.
"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from evaluation import dry_run  # noqa: E402
from evaluation.projectile import simulate_shot  # noqa: E402
from perception.virtual_pnp import VirtualPnPConfig  # noqa: E402

CLEAN_PNP = VirtualPnPConfig(depth_sigma_frac=(0.0, 0.0), lateral_sigma_px=(0.0, 0.0),
                             yaw_sigma_deg=(0.0, 0.0), depth_bias_frac=(0.0, 0.0),
                             xyz_bias_m=(0.0, 0.0), yaw_bias_deg=(0.0, 0.0), latency_s=(0.0, 0.0),
                             jitter_s=0.0, dropout_p=0.0, outlier_p=0.0)


class DryRunTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.static = dry_run.run(dry_run.DryRunConfig(duration_s=3.0, spin_rad_s=0.0, seed=3,
                                                      pnp=CLEAN_PNP))
        cls.spinning = dry_run.run(dry_run.DryRunConfig(duration_s=3.0, spin_rad_s=6.0, seed=3,
                                                        pnp=CLEAN_PNP))

    def test_chain_produces_finite_observations(self):
        self.assertTrue(self.static["observation_finite"])
        self.assertEqual(self.static["observation_dim"], 21)
        for key, value in self.static.items():
            if isinstance(value, float):
                self.assertTrue(np.isfinite(value), key)

    def test_static_target_is_hit_by_the_baseline_chain(self):
        self.assertGreater(self.static["shots"], 5)
        self.assertGreater(self.static["hit_rate"], 0.5, self.static)

    def test_spinning_target_defeats_constant_velocity_prediction(self):
        """A documented limitation, kept as a regression: CV prediction must not "pass" spin."""

        self.assertLess(self.spinning["hit_rate"], self.static["hit_rate"])
        self.assertGreater(self.spinning["mean_aim_error_deg"], 2.0)

    def test_latency_and_age_are_reported(self):
        # the clean config has zero latency by construction, so measure the age on a realistic one
        realistic = dry_run.run(dry_run.DryRunConfig(duration_s=1.0, spin_rad_s=0.0, seed=3))
        self.assertGreater(realistic["mean_measurement_age_s"], 0.0)
        self.assertLessEqual(realistic["mean_measurement_age_s"], 0.12)   # 5-70 ms + frame grid
        self.assertGreaterEqual(self.static["frames_seen"], 200)
        self.assertEqual(self.static["frames_dropped"], 0)

    def test_evaluation_uses_its_own_projectile_model(self):
        """§15: the objective must not be scored by the solver that produced the aim."""

        self.assertEqual(simulate_shot.__module__, "evaluation.projectile")
        self.assertEqual(dry_run.simulate_shot.__module__, "evaluation.projectile")
        from ballistic.solver import _integrate
        self.assertNotEqual(_integrate.__module__, simulate_shot.__module__)

    def test_dropout_scenario_still_runs_and_reports_frames(self):
        out = dry_run.run(dry_run.DryRunConfig(
            duration_s=1.0, spin_rad_s=2.0, seed=5,
            pnp=VirtualPnPConfig(dropout_p=0.2, burst_dropout_frames=(1, 3))))
        self.assertTrue(out["observation_finite"])
        self.assertGreater(out["frames_dropped"], 0)
        self.assertGreater(out["frames_seen"], 0)


if __name__ == "__main__":
    unittest.main()
