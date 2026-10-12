"""Data-only stdlib fixtures. No source actor, model, simulator, or renderer."""
import contextlib
import copy
import gzip
import io
import json
from pathlib import Path
import tempfile
import unittest

import compare_cross_host_strict_v1 as c


class StrictComparatorTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="strict_comparator_fixture_")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.left, self.right = self.root / "left", self.root / "right"
        self.actor = [{"request": {"control_time_ns": 20_000_000_000,
            "frame": {"image": {"path": "/old/frame.png", "sha256": "pixels"}}},
            "response": {"clock_time_ns": 20_000_000_000, "tracking": True,
                         "fire": False, "direction": [1.0, 0.0, 0.0]}}]
        self.events = {name: [] for name in c.EVENT_FILES}
        self.events["fire_transport.json.gz"] = [{"pending_count": 2,
            "released_events": [
                {"sequence": 1, "due_ns": 20_000_000_000, "level": True},
                {"sequence": 2, "due_ns": 20_000_000_000, "level": False}]}]
        self.events["fire_attempts.json.gz"] = [{"feeder_ready": True,
            "launched": True, "uid": "0:1", "time_ns": 20_000_000_000}]
        self.summary = {"status": "completed", "case_sha256": "fixture_case",
            "variant": "fixture_source", "protocol_id": "fixture_protocol",
            "counts": {"control_ticks": 2501}, "windows": {}, "first_kill": {}}
        self.write(self.left)
        self.write(self.right)

    def write(self, root, actor=None, events=None, summary=None, environment=None):
        root.mkdir(exist_ok=True)
        root.joinpath("summary.json").write_text(json.dumps(
            self.summary if summary is None else summary))
        for name, rows in [("actor.jsonl.gz", self.actor if actor is None else actor),
                           ("environment.jsonl.gz", [] if environment is None else environment)]:
            with gzip.open(root / name, "wt") as stream:
                for row in rows:
                    stream.write(json.dumps(row) + "\n")
        for name, rows in (self.events if events is None else events).items():
            with gzip.open(root / name, "wt") as stream:
                json.dump(rows, stream)

    def check(self, **kwargs):
        return c.compare(self.left, self.right, **kwargs)

    def test_exact_and_all_eight_log_families(self):
        report = self.check()
        self.assertEqual(report["classification"], "exact_functional_match")
        self.assertEqual(set(report["compared_record_counts"]), set(c.LINE_FILES + c.EVENT_FILES))
        self.assertFalse(report["performance_equivalence_claimed"])

    def test_one_ns_cannot_hide_in_float_tolerance(self):
        actor = copy.deepcopy(self.actor)
        actor[0]["response"]["clock_time_ns"] += 1
        self.write(self.right, actor=actor)
        report = self.check(atol=1e9, rtol=1.0)
        self.assertEqual(report["counts"]["integer_difference"], 1)
        self.assertEqual(report["classification"], "strict_differences")

    def test_integer_count_exact(self):
        summary = copy.deepcopy(self.summary)
        summary["counts"]["control_ticks"] += 1
        self.write(self.right, summary=summary)
        self.assertEqual(self.check(atol=1e9)["counts"]["integer_difference"], 1)

    def test_same_due_queue_order_exact(self):
        events = copy.deepcopy(self.events)
        events["fire_transport.json.gz"][0]["released_events"].reverse()
        self.write(self.right, events=events)
        report = self.check(atol=1e9, rtol=1.0)
        self.assertGreater(report["counts"]["integer_difference"], 0)
        self.assertGreater(report["counts"]["boolean_difference"], 0)

    def test_feeder_change_exact(self):
        events = copy.deepcopy(self.events)
        events["fire_attempts.json.gz"][0]["feeder_ready"] = False
        self.write(self.right, events=events)
        self.assertEqual(self.check(atol=1e9)["counts"]["boolean_difference"], 1)

    def test_bool_is_not_integer(self):
        actor = copy.deepcopy(self.actor)
        actor[0]["response"]["tracking"] = 1
        self.write(self.right, actor=actor)
        self.assertEqual(self.check()["counts"]["type_difference"], 1)

    def test_integer_is_not_float(self):
        actor = copy.deepcopy(self.actor)
        actor[0]["response"]["clock_time_ns"] = 20_000_000_000.0
        self.write(self.right, actor=actor)
        self.assertEqual(self.check()["counts"]["type_difference"], 1)

    def test_uid_exact(self):
        events = copy.deepcopy(self.events)
        events["fire_attempts.json.gz"][0]["uid"] = "0:2"
        self.write(self.right, events=events)
        self.assertEqual(self.check(atol=1e9)["counts"]["uid_difference"], 1)

    def test_numeric_uid_exact(self):
        diagnostic = c.Diagnostic(1e9, 1)
        diagnostic.walk({"uid": 1.0}, {"uid": 1.000000001}, "fixture")
        self.assertEqual(diagnostic.counts["uid_difference"], 1)

    def test_float_small_drift_is_reported_not_exact(self):
        actor = copy.deepcopy(self.actor)
        actor[0]["response"]["direction"][0] += 1e-9
        self.write(self.right, actor=actor)
        report = self.check()
        self.assertEqual(report["classification"], "float_drift_only")
        self.assertEqual(report["counts"]["float_within_tolerance"], 1)
        self.assertEqual(report["strict_difference_count"], 0)
        self.assertFalse(report["exact_functional_match"])

    def test_float_outside_tolerance(self):
        actor = copy.deepcopy(self.actor)
        actor[0]["response"]["direction"][0] += 0.01
        self.write(self.right, actor=actor)
        self.assertEqual(self.check()["counts"]["float_outside_tolerance"], 1)

    def test_pixel_hash_difference_separate(self):
        actor = copy.deepcopy(self.actor)
        actor[0]["request"]["frame"]["image"]["sha256"] = "changed pixels"
        self.write(self.right, actor=actor)
        report = self.check(atol=1e9)
        self.assertEqual(report["changed_pixel_hashes"], 1)
        self.assertEqual(report["compared_pixel_hashes"], 1)
        self.assertEqual(report["strict_difference_count"], 1)

    def test_missing_records_and_field_are_not_tolerated(self):
        actor = copy.deepcopy(self.actor)
        del actor[0]["response"]["tracking"]
        actor.append(copy.deepcopy(actor[0]))
        self.write(self.right, actor=actor)
        report = self.check()
        self.assertEqual(report["counts"]["missing_field"], 1)
        self.assertEqual(report["counts"]["length_difference"], 1)

    def test_environment_and_all_event_files_are_compared(self):
        for name in c.EVENT_FILES:
            with self.subTest(name=name):
                events = copy.deepcopy(self.events)
                events[name].append({"event": "extra fixture event"})
                self.write(self.right, events=events)
                self.assertEqual(self.check()["counts"]["length_difference"], 1)
        self.write(self.right, environment=[{"step": 1}])
        self.assertEqual(self.check()["counts"]["length_difference"], 1)

    def test_only_artifact_paths_and_wall_costs_excluded(self):
        actor = copy.deepcopy(self.actor)
        actor[0]["request"]["frame"]["image"]["path"] = "/new/frame.png"
        actor[0]["wall_seconds"] = 999.0
        self.write(self.right, actor=actor)
        self.assertTrue(self.check()["exact_functional_match"])

    def test_output_refuses_overwrite_and_cli_codes(self):
        output = self.root / "report.json"
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(c.main([str(self.left), str(self.right), "--out", str(output)]), 0)
            content = output.read_bytes()
            self.assertEqual(c.main([str(self.left), str(self.right), "--out", str(output)]), 2)
            self.assertEqual(output.read_bytes(), content)
        with self.assertRaises(FileExistsError):
            c.write_report(output, {"replacement": True})
        events = copy.deepcopy(self.events)
        events["fire_attempts.json.gz"][0]["feeder_ready"] = False
        self.write(self.right, events=events)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(c.main([str(self.left), str(self.right), "--out", str(self.root / "diff.json")]), 1)

    def test_missing_event_file_rejected(self):
        (self.right / "fire_attempts.json.gz").unlink()
        with self.assertRaises(FileNotFoundError):
            self.check()

    def test_identity_mismatch_rejected(self):
        for key in ("case_sha256", "variant", "protocol_id"):
            with self.subTest(key=key):
                summary = copy.deepcopy(self.summary)
                summary[key] = "other"
                self.write(self.right, summary=summary)
                with self.assertRaises(ValueError):
                    self.check()

    def test_nonfinite_and_invalid_tolerances_rejected(self):
        for bad in (-1.0, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                self.check(atol=bad)
        with self.assertRaises(ValueError):
            c.parse_json('{"bad": NaN}')
        with self.assertRaises(ValueError):
            c.parse_json('{"bad": 1e999}')
        actor = copy.deepcopy(self.actor)
        actor[0]["response"]["direction"][0] = float("inf")
        self.write(self.right, actor=actor)
        with self.assertRaises(ValueError):
            self.check()


if __name__ == "__main__":
    unittest.main()
