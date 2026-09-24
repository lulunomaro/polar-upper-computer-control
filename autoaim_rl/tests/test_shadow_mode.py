"""Goal §27: shadow mode must record, never actuate, and summarise offline."""

from __future__ import annotations

import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from deployment.shadow_mode import ShadowLogger, ShadowRecord, summarise  # noqa: E402


def _record(**kw) -> ShadowRecord:
    base = dict(t=0.0, pnp_x=5.0, pnp_y=0.0, pnp_z=0.35, pnp_armor_yaw=0.0,
                pnp_confidence=0.8, pnp_age_s=0.03, traditional_yaw=0.0, traditional_pitch=0.0,
                rl_yaw=0.0, rl_pitch=0.0, rl_dx=0.0, rl_dy=0.0, rl_dz=0.0, rl_fire=False,
                traditional_fire=False)
    base.update(kw)
    return ShadowRecord(**base)


class ShadowModeTests(unittest.TestCase):
    def test_records_are_written_and_summarised(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "shadow.jsonl"
            with ShadowLogger(path, flush_every=10) as log:
                for k in range(40):
                    log.log(_record(t=k * 0.01, rl_yaw=0.01, traditional_yaw=0.0,
                                    rl_fire=(k % 2 == 0)))
                self.assertEqual(log.records_written, 40)
            lines = path.read_text(encoding="utf8").strip().splitlines()
            self.assertEqual(len(lines), 40)
            self.assertIn("rl_dx", json.loads(lines[0]))
            summary = summarise(path)
            self.assertEqual(summary["records"], 40)
            self.assertGreater(summary["mean_yaw_difference_deg"], 0.0)
            self.assertAlmostEqual(summary["fire_disagreement_frac"], 0.5, places=6)
            self.assertGreater(summary["within_tolerance_frac"], 0.0)

    def test_correction_length_is_not_a_prediction_error(self):
        """The residual and the predicted-point error are different quantities (goal 27).

        The log used to offer only rl_dx/dy/dz -- a correction bounded by 0.5 m -- under the name
        "prediction_error", which cannot answer where each system thought the target would be.
        """

        record = _record(rl_dx=0.3, rl_dy=0.4, rl_dz=0.0)
        self.assertAlmostEqual(record.correction_m(), 0.5, places=9)
        # no ground truth and no predicted points in this record -> nan, never a silent zero
        self.assertTrue(math.isnan(record.prediction_error()))
        self.assertTrue(math.isnan(record.disagreement_m()))

    def test_prediction_error_uses_the_predicted_point_and_the_truth(self):
        record = _record(rl_hit_x=5.0, rl_hit_y=0.3, rl_hit_z=0.35,
                         actual_target_x=5.0, actual_target_y=0.0, actual_target_z=0.35)
        self.assertAlmostEqual(record.prediction_error(), 0.3, places=9)
        # a partial point is still "missing": never half a distance
        self.assertTrue(math.isnan(_record(rl_hit_x=1.0).prediction_error()))

    def test_disagreement_compares_the_two_predicted_points(self):
        record = _record(rl_hit_x=5.0, rl_hit_y=0.2, rl_hit_z=0.35,
                         traditional_hit_x=5.0, traditional_hit_y=-0.2, traditional_hit_z=0.35)
        self.assertAlmostEqual(record.disagreement_m(), 0.4, places=9)

    def test_summarise_reports_nan_when_there_is_no_ground_truth(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "shadow.jsonl"
            with ShadowLogger(path, flush_every=1) as log:
                for k in range(5):
                    log.log(_record(t=k * 0.01, rl_dx=0.1))
            summary = summarise(path)
            self.assertEqual(summary["records"], 5)
            self.assertAlmostEqual(summary["mean_correction_m"], 0.1, places=9)
            self.assertTrue(math.isnan(summary["prediction_error_m_mean"]))
            self.assertEqual(summary["prediction_error_rows"], 0)
            self.assertGreaterEqual(summary["mean_rl_step_rad"], 0.0)

    def test_logger_has_no_command_output(self):
        """The point of shadow mode: there must be no way to actuate from here."""

        public = [name for name in dir(ShadowLogger) if not name.startswith("_")]
        for forbidden in ("command", "publish", "send", "actuate", "set", "write_command"):
            self.assertNotIn(forbidden, public)


if __name__ == "__main__":
    unittest.main()
