"""CPU-only archive mutations; no actor, renderer, simulator, or network.

The synthetic fixture is a queue/ledger fixture, never a physical episode or
benchmark score. When available, three untouched real archives are also checked.
"""
from __future__ import annotations

import copy
import gzip
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from fire_archive_review import FireArchiveError, audit, audit_records, load_archive
import importlib
module = importlib.import_module("fire_archive_review.audit")


def synthetic_records():
    """Construct saved-shape records from only the declared queue contract."""
    case = dict(pair_id="synthetic_fire_archive_not_physical_evidence", dr_label="none",
                dr=dict(module.NOMINAL_DR), warmup_s=0.1, scoring_end_s=3.0,
                settlement_end_s=6.01)
    case["case_sha256"] = hashlib.sha256(json.dumps(case, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    records = {key: [] for key in module.FILES}
    records["case"] = case
    summary = dict(status="completed", protocol_id="portable-rmcs-dynamic-kinematic-stage1-v1",
                   adapter_identity="rmcs-sync-rebuild-v2", case_sha256=case["case_sha256"],
                   pair_id=case["pair_id"], variant="synthetic", source_calls=601,
                   simulation_seconds=6.01, counts=dict(scoring_ticks=0, tracking_ticks=0,
                   source_fire_ticks=0, applied_fire_ticks=0, fire_without_tracking=0))
    records["summary"] = summary
    records["provenance"] = dict(protocol_id=summary["protocol_id"], variant="synthetic",
        adapter_identity=summary["adapter_identity"], case=copy.deepcopy(case),
        implementation_sha256=dict(module.SUPPORTED_IMPLEMENTATIONS))
    queue = module._queue_class()(80, step_ns=500_000)
    last_reasons = None
    heat, ammo, locked, last_fire = 0.0, 750, False, None
    tracking = False

    def event(kind, step, **extra):
        records["referee"].append(dict(sequence=len(records["referee"]), episode=0,
             sim_time=step / 2000, type=kind, **extra))

    event("reset", 0)
    event("presence", 0, control=[], supply=[])
    for step in range(12020):
        if step and step % 200 == 0:
            heat = max(0.0, heat - 3.0)
            if heat == 0:
                locked = False
        scoring = 200 <= step < 6000
        decision = payload = row = None
        if step % 20 == 0:
            tracking = not (step < 40 or 1000 <= step < 1040)
            # Include delayed ordinary False while True is still active, then
            # a safety clear with queued events and a long heat-lock interval.
            decision = tracking and not (400 <= step < 460)
            response = dict(status="ok", runner_identity="rmcs-sync-rebuild-v2",
                direction_frame="world", episode=0, clock_time_ns=step*500_000,
                control_time_ns=step*500_000, time_s=step/2000,
                tracking=tracking, should_shoot=decision, result_exposure_time_s=None)
            command = dict(force_x=0.0, force_y=0.0, yaw_torque=0.0,
                           gimbal_yaw=0.0, gimbal_pitch=0.0, fire=tracking and decision)
            row = dict(step=step, time_s=step/2000,
                request=dict(episode=0, control_time_ns=step*500_000, frame=None),
                response=response, own=dict(hp=400, heat=heat, ammo=ammo),
                raw_command=copy.deepcopy(command), command=command, audit={})
            payload = dict(control_ns=step*500_000, source_frame_id=None,
                           exposure_ns=None, result_exposure_time_s=None)
        reasons = ([] if tracking else ["no_tracking"]) + ([] if scoring else ["outside_scoring"])
        snap = queue.advance(step, decision, safe=not reasons, reasons=reasons, payload=payload)
        if decision is not None or snap["released_events"] or reasons != last_reasons:
            records["transport"].append(copy.deepcopy(snap))
        last_reasons = reasons
        if row is not None:
            row["audit"] = dict(fire_transport=copy.deepcopy(snap), applied_fire=snap["applied_level"],
                                scoring_window_gate=scoring)
            row["command"]["fire"] = snap["applied_level"]
            records["actors"].append(row)
            if scoring:
                c = summary["counts"]
                c["scoring_ticks"] += 1
                c["tracking_ticks"] += tracking
                c["source_fire_ticks"] += decision
                c["applied_fire_ticks"] += snap["applied_level"]
                c["fire_without_tracking"] += decision and not tracking
        event("presence", step, control=[], supply=[])
        if snap["applied_level"]:
            ready = last_fire is None or step-last_fire >= 100
            allowed = not locked and ammo > 0 if ready else None
            launched = allowed is True
            uid = f"0:{len(records['launches'])}" if launched else None
            records["attempts"].append(dict(physics_step=step, time_ns=step*500_000,
                source_request=snap["requested_level"], delayed_level=snap["delayed_level"],
                applied_level=snap["applied_level"], transport_event=copy.deepcopy(snap["active_event"]),
                feeder_ready=ready, referee_allowed=allowed, launched=launched, uid=uid))
            if launched:
                heat += 10
                ammo -= 1
                last_fire = step
                locked = heat > 260
                records["launches"].append(dict(uid=uid, physics_step=step, launch_ns=step*500_000,
                    time_s=step/2000, transport_event=copy.deepcopy(snap["active_event"])))
                event("fire", step, projectile_uid=uid, robot_id="red_sentry", caliber="17mm", ammo=ammo, heat=heat)
    return records


class ArchiveMutationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.original = synthetic_records()

    def setUp(self):
        self.r = copy.deepcopy(self.original)

    def rejected(self, pattern=None):
        with self.assertRaisesRegex(FireArchiveError, pattern or ".+"):
            audit_records(self.r)

    def attempt(self, predicate):
        return next(i for i, x in enumerate(self.r["attempts"]) if predicate(x))

    def test_complete_synthetic_positive_and_no_input_mutation(self):
        before = copy.deepcopy(self.r)
        result = audit_records(self.r)
        self.assertEqual(before, self.r)
        self.assertEqual(result["control_rows_verified"], 601)
        self.assertGreater(result["ordinary_false_while_delayed_true_steps"], 0)
        self.assertGreater(result["feeder_not_ready_attempts"], 0)
        self.assertGreater(result["feeder_ready_referee_rejected_attempts"], 0)
        self.assertGreater(result["safety_clear_events_with_pending"], 0)

    def test_empty_transport(self):
        self.r["transport"] = []
        self.rejected("transport")

    def test_last_event_only_transport(self):
        self.r["transport"] = self.r["transport"][-1:]
        self.rejected("transport")

    def test_transport_loses_interior_row(self):
        self.r["transport"].pop(90)
        self.rejected("transport")

    def test_transport_loses_tail(self):
        self.r["transport"].pop()
        self.rejected("transport")

    def test_transport_duplicate(self):
        self.r["transport"].insert(20, copy.deepcopy(self.r["transport"][20]))
        self.rejected("transport")

    def test_transport_reordered(self):
        self.r["transport"][20:22] = self.r["transport"][20:22][::-1]
        self.rejected("transport")

    def test_transport_extra_end_row(self):
        self.r["transport"].append(copy.deepcopy(self.r["transport"][-1]))
        self.rejected("transport")

    def test_actor_transport_inconsistent(self):
        self.r["actors"][25]["audit"]["fire_transport"]["next_sequence"] += 1
        self.rejected("actor")

    def test_paired_transport_actor_forgery_rejected_by_replay(self):
        for collection in (self.r["transport"], [r["audit"]["fire_transport"] for r in self.r["actors"]]):
            collection[25]["pending_count"] += 1
        self.rejected("pending_count")

    def test_actor_missing_control(self):
        self.r["actors"].pop(12)
        self.rejected("control coverage")

    def test_actor_reordered(self):
        self.r["actors"][12:14] = self.r["actors"][12:14][::-1]
        self.rejected("actor")

    def test_actor_duplicate_same_length(self):
        self.r["actors"][12] = copy.deepcopy(self.r["actors"][11])
        self.rejected("actor")

    def test_missing_cooldown_attempt(self):
        self.r["attempts"].pop(self.attempt(lambda a: not a["feeder_ready"]))
        self.rejected("attempt")

    def test_missing_heat_lock_attempt(self):
        self.r["attempts"].pop(self.attempt(lambda a: a["feeder_ready"] and a["referee_allowed"] is False))
        self.rejected("attempt")

    def test_only_successful_attempts(self):
        self.r["attempts"] = [a for a in self.r["attempts"] if a["launched"]]
        self.rejected("attempt")

    def test_attempt_loses_tail(self):
        self.r["attempts"].pop()
        self.rejected("attempt")

    def test_attempt_loses_first(self):
        self.r["attempts"].pop(0)
        self.rejected("attempt")

    def test_attempt_reordered(self):
        self.r["attempts"][20:22] = self.r["attempts"][20:22][::-1]
        self.rejected("attempt")

    def test_attempt_duplicate(self):
        self.r["attempts"].insert(20, copy.deepcopy(self.r["attempts"][20]))
        self.rejected("attempt")

    def test_attempt_extra_at_end(self):
        self.r["attempts"].append(copy.deepcopy(self.r["attempts"][-1]))
        self.rejected("attempt")

    def test_attempt_wrong_source_request(self):
        self.r["attempts"][0]["source_request"] = not self.r["attempts"][0]["source_request"]
        self.rejected("source_request")

    def test_attempt_wrong_active_event(self):
        self.r["attempts"][0]["transport_event"]["sequence"] += 1
        self.rejected("transport_event")

    def test_attempt_wrong_feeder_ready(self):
        self.r["attempts"][1]["feeder_ready"] = True
        self.rejected("feeder_ready")

    def test_attempt_false_allowed_heat_rejection(self):
        i = self.attempt(lambda a: a["feeder_ready"] and a["referee_allowed"] is False)
        self.r["attempts"][i]["referee_allowed"] = True
        self.rejected("referee_allowed")

    def test_attempt_integer_instead_of_bool(self):
        self.r["attempts"][0]["launched"] = 1
        self.rejected("type mismatch")

    def test_failed_attempt_must_have_null_uid(self):
        i = self.attempt(lambda a: not a["launched"])
        self.r["attempts"][i]["uid"] = "0:999"
        self.rejected("uid")

    def test_ordinary_false_must_not_truncate_delayed_true(self):
        self.r["attempts"] = [a for a in self.r["attempts"] if a["source_request"]]
        self.rejected("attempt")

    def test_ordinary_false_early_actor_cutoff(self):
        row = next(a for a in self.r["actors"] if not a["response"]["should_shoot"] and a["command"]["fire"])
        row["command"]["fire"] = row["audit"]["applied_fire"] = False
        self.rejected("applied_fire")

    def test_clear_before_release_order_must_be_preserved(self):
        index = next(i for i, t in enumerate(self.r["transport"]) if t["discarded_pending_count"])
        for t in (self.r["transport"][index], self.r["actors"][index]["audit"]["fire_transport"]):
            t["released_events"] = [copy.deepcopy(self.r["transport"][index-1]["enqueued_event"])]
        self.rejected("released_events")

    def test_queue_generation_cannot_be_reused_after_clear(self):
        index = next(i for i, t in enumerate(self.r["transport"]) if t["discarded_pending_count"])
        for t in (self.r["transport"][index], self.r["actors"][index]["audit"]["fire_transport"]):
            t["generation"] -= 1
        self.rejected("generation")

    def test_queue_payload_must_come_from_actor_request_response(self):
        index = next(i for i, t in enumerate(self.r["transport"]) if t["enqueued_event"])
        for t in (self.r["transport"][index], self.r["actors"][index]["audit"]["fire_transport"]):
            t["enqueued_event"]["payload"]["source_frame_id"] = 999
        self.rejected("source_frame_id")

    def test_false_decision_delay_cannot_be_zero(self):
        index = next(i for i, t in enumerate(self.r["transport"]) if t["enqueued_event"] and not t["decision_level"])
        self.r["transport"][index]["enqueued_event"]["due_step"] = self.r["transport"][index]["step"]
        self.rejected("due_step")

    def test_launch_missing(self):
        self.r["launches"].pop(0)
        self.rejected("launch")

    def test_launch_reordered(self):
        self.r["launches"][:2] = self.r["launches"][:2][::-1]
        self.rejected("launch")

    def test_launch_duplicate(self):
        self.r["launches"].append(copy.deepcopy(self.r["launches"][-1]))
        self.rejected("launch")

    def test_launch_clock_wrong(self):
        self.r["launches"][0]["launch_ns"] += 500_000
        self.rejected("launch_ns")

    def test_launch_transport_wrong(self):
        self.r["launches"][0]["transport_event"]["release_ns"] += 500_000
        self.rejected("transport_event")

    def test_referee_sequence_missing(self):
        self.r["referee"].pop(20)
        self.rejected("sequence")

    def test_referee_presence_missing_even_if_renumbered(self):
        self.r["referee"].pop(20)
        for i, event in enumerate(self.r["referee"]):
            event["sequence"] = i
        self.rejected("presence coverage")

    def test_target_fire_unsupported(self):
        next(e for e in self.r["referee"] if e["type"] == "fire")["robot_id"] = "blue_infantry"
        self.rejected("shooter fired")

    def test_own_hp_changed_unsupported(self):
        self.r["actors"][40]["own"]["hp"] = 399
        self.rejected("own HP")

    def test_paused_unsupported(self):
        self.r["referee"][20]["type"] = "pause"
        self.rejected("unsupported referee")

    def test_source_failed(self):
        self.r["actors"][50]["response"]["status"] = "failed"
        self.rejected("source response")

    def test_source_clock_wrong(self):
        self.r["actors"][50]["response"]["clock_time_ns"] += 1
        self.rejected("clock_time_ns")

    def test_source_untracked_decision_change_cannot_be_hidden(self):
        self.r["actors"][0]["response"]["should_shoot"] = True
        self.rejected("requested_level")

    def test_summary_not_completed(self):
        self.r["summary"]["status"] = "running"
        self.rejected("complete normally")

    def test_summary_false_counter(self):
        self.r["summary"]["counts"]["applied_fire_ticks"] += 1
        self.rejected("counts")

    def test_saved_queue_implementation_wrong(self):
        self.r["provenance"]["implementation_sha256"]["timing_revision/fire_level_delay.py"] = "0" * 64
        self.rejected("unsupported saved implementation")

    def test_frozen_queue_tamper_rejected_without_importing_it(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as name:
            root = Path(name)
            (root/"timing_revision").mkdir()
            (root/"timing_revision/fire_level_delay.py").write_text("raise RuntimeError('must not execute')\n")
            with patch.object(module, "RUNTIME", root):
                self.rejected("pure queue source hash mismatch")


class RealArchiveTests(unittest.TestCase):
    def test_original_archives_and_real_log_mutations(self):
        reference = ROOT.parent
        paths = [
            reference/"autoaim-benchmark-repro-timing-v4/runs/qualification/candidate_02",
            reference/"autoaim-benchmark-repro-timing-v4/runs/formal/nominal_2.5m_p4pi_none_s1729/user_07pitch_rebuilt",
            reference/"autoaim-benchmark-repro-timing-v4-latest/runs/formal/nominal_2.5m_p4pi_none_s1729/candidate_latest_079a7fe",
        ]
        if not all(path.is_dir() for path in paths):
            self.skipTest("external old real archive fixtures are not installed")
        for path, expected in zip(paths, [(601, 660, 15), (2501, 11120, 70), (2501, 11580, 62)]):
            with self.subTest(positive=path.name):
                report = audit(path)
                self.assertEqual((report["transport_events_verified"], report["attempt_rows_verified"],
                                  report["successful_launches_verified"]), expected)
        original, before = load_archive(paths[0])
        mutations = {
            "last_event_only": lambda r: r.update(transport=r["transport"][-1:]),
            "transport_tail": lambda r: r["transport"].pop(),
            "failed_attempt": lambda r: r["attempts"].pop(next(i for i, a in enumerate(r["attempts"]) if not a["launched"])),
            "attempt_duplicate": lambda r: r["attempts"].insert(1, copy.deepcopy(r["attempts"][0])),
            "attempt_reorder": lambda r: r["attempts"].__setitem__(slice(1, 3), r["attempts"][1:3][::-1]),
            "actor_mismatch": lambda r: r["actors"][80]["audit"]["fire_transport"].update(pending_count=999),
        }
        for name, mutate in mutations.items():
            with self.subTest(real_mutation=name):
                records = copy.deepcopy(original)
                mutate(records)
                with self.assertRaises(FireArchiveError):
                    audit_records(records)
        # Original compressed bytes are unchanged, including after all attacks.
        self.assertEqual(before, load_archive(paths[0])[1])
        formal = load_archive(paths[1])[0]
        index = next(i for i, a in enumerate(formal["attempts"]) if a["feeder_ready"] and a["referee_allowed"] is False)
        formal["attempts"].pop(index)
        with self.assertRaisesRegex(FireArchiveError, "attempt"):
            audit_records(formal)


class FileInputTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir=Path(__file__).parent)
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)
        records = synthetic_records()
        for key, name in module.FILES.items():
            if name.endswith("jsonl.gz"):
                data = "".join(json.dumps(row) + "\n" for row in records[key]).encode()
            else:
                data = json.dumps(records[key]).encode()
            (self.path/name).write_bytes(gzip.compress(data) if name.endswith(".gz") else data)

    def test_file_positive(self):
        self.assertEqual(audit(self.path)["control_rows_verified"], 601)

    def test_missing_attempt_file(self):
        (self.path/"fire_attempts.json.gz").unlink()
        with self.assertRaises(FireArchiveError):
            audit(self.path)

    def test_failure_file_blocks_completed_summary(self):
        (self.path/"failure.json").write_text("{}")
        with self.assertRaisesRegex(FireArchiveError, "failure.json"):
            audit(self.path)

    def test_truncated_gzip(self):
        path = self.path/"fire_transport.json.gz"
        path.write_bytes(path.read_bytes()[:-12])
        with self.assertRaises(FireArchiveError):
            audit(self.path)

    def test_duplicate_json_key(self):
        (self.path/"summary.json").write_text('{"status":"failed","status":"completed"}')
        with self.assertRaisesRegex(FireArchiveError, "duplicate JSON"):
            audit(self.path)

    def test_nonfinite_json(self):
        (self.path/"summary.json").write_text('{"status":NaN}')
        with self.assertRaisesRegex(FireArchiveError, "nonfinite JSON"):
            audit(self.path)


if __name__ == "__main__":
    unittest.main(verbosity=2)
