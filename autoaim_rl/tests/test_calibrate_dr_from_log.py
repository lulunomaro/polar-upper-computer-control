"""Goal §30: a robot log has to turn into a *checked* DR proposal, not a hand-wave."""

from __future__ import annotations

import csv
import math
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from calibrate_dr_from_log import analyse, load_rows, proposal   # noqa: E402
from common.config import load_config                            # noqa: E402

LATENCY = 0.040
SPEED = 24.5
FIRE_DELAY = 0.015


def synthetic_rows(frames: int = 200, missed_every: int = 20, shots: int = 40) -> list[dict]:
    rows: list[dict] = []
    t = 0.0
    for i in range(frames):
        if i % missed_every == 0 and i > 0:
            t += 1.0 / 30.0            # a dropped frame: no row, so the gap doubles
            continue
        rows.append({"kind": "frame", "t_capture": t, "t_emit": t + LATENCY,
                     "x": 5.0, "y": 0.1 * math.sin(i), "z": 0.35, "armor_yaw": 0.0,
                     "confidence": 0.8})
        t += 1.0 / 30.0
    for i in range(shots):
        rows.append({"kind": "shot", "t_cmd": float(i), "t_muzzle": float(i) + FIRE_DELAY,
                     "muzzle_speed": SPEED + 0.2 * ((i % 5) - 2), "yaw": 0.0, "pitch": 0.03,
                     "impact_x": 5.0, "impact_y": 0.02 * ((i % 3) - 1), "impact_z": 0.35})
    return rows


class AnalyseTest(unittest.TestCase):
    def test_recovers_latency_dropout_speed_and_delay(self):
        measured = analyse(synthetic_rows())
        self.assertAlmostEqual(measured["vision_latency_s"]["mean"], LATENCY, delta=0.002)
        self.assertGreater(measured["dropout"]["rate"], 0.02)         # frames are missing
        self.assertLess(measured["dropout"]["rate"], 0.20)
        self.assertAlmostEqual(measured["bullet_speed_mps"]["mean"], SPEED, delta=0.5)
        self.assertAlmostEqual(measured["fire_delay_s"]["mean"], FIRE_DELAY, delta=0.002)
        self.assertGreater(measured["dispersion_mrad"]["mean"], 0.0)

    def test_counts_each_event_kind(self):
        measured = analyse(synthetic_rows(frames=60, shots=10))
        self.assertEqual(measured["counts"]["shot"], 10)
        self.assertGreater(measured["counts"]["frame"], 50)
        self.assertEqual(measured["counts"]["cmd"], 0)

    def test_empty_log_is_not_an_error(self):
        measured = analyse([])
        self.assertEqual(measured["counts"]["frame"], 0)

    def test_motor_rate_gain_is_measured(self):
        rows = [{"kind": "cmd", "t": float(i), "yaw_rate_cmd": 1.0, "pitch_rate_cmd": 0.5,
                 "yaw_rate_meas": 0.8, "pitch_rate_meas": 0.45} for i in range(20)]
        measured = analyse(rows)
        self.assertAlmostEqual(measured["rate_gain"]["mean"], 0.825, delta=0.05)


class ProposalTest(unittest.TestCase):
    def test_proposal_names_the_config_keys_it_would_change(self):
        """Every proposed key must exist in the yaml, or the report's "current" column is empty.

        Measured 2026-09-24: the table named system.vision_latency_ms, shooter.bullet_speed_mps and
        sensor.dropout_p, none of which the yaml declares, so every proposal printed current {} -- the
        comparison the report exists to make.  The stronger check is therefore "the key resolves".
        """

        config = load_config("domain_randomization")
        measured = analyse(synthetic_rows())
        rows = proposal(measured, config)
        for row in rows:
            section, key = row["config"].split(".", 1)
            self.assertIn(section, config, row["config"])
            self.assertIn(key, config[section], row["config"])
            self.assertTrue(row["current"], "current value empty for " + row["config"])
            self.assertIn("measured", row)
        keys = {row["config"] for row in rows}
        self.assertIn("perception.latency_s", keys)
        self.assertIn("shooter.bullet_speed_nominal", keys)
        self.assertIn("perception.far_dropout_p", keys)

    def test_file_round_trip_csv(self):
        rows = synthetic_rows(frames=40, shots=5)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "log.csv"
            with path.open("w", newline="", encoding="utf8") as handle:
                writer = csv.DictWriter(handle, fieldnames=sorted({k for r in rows for k in r}))
                writer.writeheader()
                for row in rows:
                    writer.writerow({k: row.get(k, "") for k in writer.fieldnames})
            loaded = load_rows(path)
        self.assertEqual(len(loaded), len(rows))
        measured = analyse(loaded)
        self.assertAlmostEqual(measured["fire_delay_s"]["mean"], FIRE_DELAY, delta=0.002)


if __name__ == "__main__":
    unittest.main()
