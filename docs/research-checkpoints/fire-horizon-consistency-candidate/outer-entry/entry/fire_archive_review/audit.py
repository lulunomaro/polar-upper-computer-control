"""Audit complete nominal fire archives without running the actor or simulator.

The queue replay deliberately reuses the SHA-256-pinned, pure declared queue.
It is an archive completeness/consistency test, NOT an independent physical
model or a claim that saved source responses reproduce native execution.
"""
from __future__ import annotations

import argparse
import gzip
import hashlib
import json
import math
from pathlib import Path
import sys
import types
import zlib

HERE = Path(__file__).resolve().parent
RUNTIME = HERE.parent / "runtime"
STEP_NS = 500_000
CONTROL_STEPS = 20
DELAY_STEPS = 80
FEEDER_STEPS = 100
NOMINAL_DR = {
    "brightness": 1.0, "noise_sigma": 0.0, "blur_sigma": 0.0,
    "latency_ms": 0.0, "drop_probability": 0.0, "focal_scale": 1.0,
    "servo_scale": 1.0, "speed_mps": 22.5,
}
PROTOCOLS = {
    "portable-rmcs-distance-dr-timing-v4",
    "portable-rmcs-distance-dr-timing-v4-code-diagnostic-v1",
    "portable-rmcs-dynamic-kinematic-stage1-v1",
}
# Pin the semantics this auditor supports. Only the first file is executed;
# the remaining hashes are checked against saved provenance, not imported.
SUPPORTED_IMPLEMENTATIONS = {
    "timing_revision/fire_level_delay.py": "4d041ff41169c95065343b2d9c2903f0cf410ceb01af53d342797186970d0ac6",
    "benchmark/fire_transport.py": "67acf6df87331aa9956aeb978c3a46d53b2297a8f342928029ae4d0ae623e985",
    "benchmark/plant.py": "6ef1383ce9cdcb9419f54c685c2eb2a22bdf5f3ea90a8a85248f603a58891ebb",
    "vendor/rm_match/match_engine.py": "673bf075d96c830cd6b4ae23521841edf8c92bd05a736dc784913950fd396a40",
    "vendor/rm_match/competition_judge.py": "3f5c353525cb34ba25683709efb672567521422c8c09054b8e9b06531beb2f47",
}
FILES = {
    "case": "case.json", "summary": "summary.json", "provenance": "provenance.json",
    "actors": "actor.jsonl.gz", "transport": "fire_transport.json.gz",
    "attempts": "fire_attempts.json.gz", "launches": "launches.json.gz",
    "referee": "referee_events.json.gz",
}


class FireArchiveError(ValueError):
    """An incomplete, inconsistent, or unsupported archive is never a pass."""


def require(ok, message):
    if not ok:
        raise FireArchiveError(message)


def exact(actual, expected, where):
    """Recursive typed comparison; in particular, 1 must not stand in for True."""
    require(type(actual) is type(expected), f"{where}: type mismatch")
    if isinstance(expected, dict):
        require(actual.keys() == expected.keys(), f"{where}: fields missing or extra")
        for key in expected:
            exact(actual[key], expected[key], f"{where}.{key}")
    elif isinstance(expected, list):
        require(len(actual) == len(expected), f"{where}: length mismatch ({len(actual)} != {len(expected)})")
        for index, (a, e) in enumerate(zip(actual, expected)):
            exact(a, e, f"{where}[{index}]")
    else:
        require(actual == expected, f"{where}: mismatch ({actual!r} != {expected!r})")


def number(value, where):
    require(type(value) in (int, float) and math.isfinite(value), f"{where}: expected finite number")
    return value


def near(value, expected, where, tolerance=1e-9):
    require(abs(number(value, where) - expected) <= tolerance, f"{where}: clock/value mismatch")


def integer(value, expected, where):
    exact(value, expected, where)


def _pairs(pairs):
    result = {}
    for key, value in pairs:
        require(key not in result, "duplicate JSON object key: " + key)
        result[key] = value
    return result


def _constant(value):
    raise FireArchiveError("nonfinite JSON constant: " + value)


def _json(data):
    return json.loads(data, object_pairs_hook=_pairs, parse_constant=_constant)


def load_archive(episode_dir):
    """Read one snapshot of the required bytes; never modify the archive."""
    directory = Path(episode_dir)
    require(not (directory / "failure.json").exists(), "failure.json exists: normal completion is required")
    records, hashes = {}, {}
    try:
        for key, filename in FILES.items():
            data = (directory / filename).read_bytes()
            hashes[filename] = hashlib.sha256(data).hexdigest()
            decoded = gzip.decompress(data) if filename.endswith(".gz") else data
            if filename.endswith(".jsonl.gz"):
                records[key] = [_json(line) for line in decoded.splitlines()]
            else:
                records[key] = _json(decoded)
    except (OSError, EOFError, UnicodeError, json.JSONDecodeError, zlib.error) as exc:
        raise FireArchiveError(f"archive file missing, truncated, or invalid: {exc}") from exc
    return records, hashes


def _queue_class():
    relative = "timing_revision/fire_level_delay.py"
    path = RUNTIME / relative
    data = path.read_bytes()
    require(hashlib.sha256(data).hexdigest() == SUPPORTED_IMPLEMENTATIONS[relative],
            "declared pure queue source hash mismatch")
    # Compile just this pure stdlib module. Do not import runtime packages or
    # create a __pycache__ anywhere in the frozen runtime.
    name = "_fire_archive_pinned_declared_queue"
    if name not in sys.modules:
        module = types.ModuleType(name)
        module.__file__ = str(path)
        sys.modules[name] = module
        try:
            exec(compile(data, str(path), "exec"), module.__dict__)
        except Exception:
            del sys.modules[name]
            raise
    return sys.modules[name].FireLevelDelay


def _step(seconds, where):
    value = number(seconds, where) * 2000
    result = round(value)
    require(abs(value - result) < 1e-8, where + ": must be on the 0.5 ms grid")
    return result


def _source(row, index, step):
    where = f"actor[{index}]"
    integer(row["step"], step, where + ".step")
    ns = step * STEP_NS
    near(row["time_s"], ns / 1e9, where + ".time_s", 1e-12)
    request, response = row["request"], row["response"]
    require(set(request) == {"episode", "control_time_ns", "frame"}, where + ": request envelope")
    integer(request["episode"], 0, where + ".request.episode")
    integer(request["control_time_ns"], ns, where + ".request.control_time_ns")
    require(response["status"] == "ok" and response["runner_identity"] == "rmcs-sync-rebuild-v2"
            and response["direction_frame"] == "world", where + ": failed/unsupported source response")
    for key, value in (("episode", 0), ("clock_time_ns", ns), ("control_time_ns", ns)):
        integer(response[key], value, where + ".response." + key)
    near(response["time_s"], ns / 1e9, where + ".response.time_s", 1e-9)
    for key in ("tracking", "should_shoot"):
        require(type(response[key]) is bool, where + ": nonboolean " + key)
    require(row["own"]["hp"] == 400, where + ": own HP changed/unsupported safety state")
    number(row["own"]["hp"], where + ".own.hp")
    command_keys = {"force_x", "force_y", "yaw_torque", "gimbal_yaw", "gimbal_pitch", "fire"}
    for key in ("raw_command", "command"):
        command = row[key]
        require(set(command) == command_keys, where + ": command fields")
        require(type(command["fire"]) is bool, where + ": command fire is not bool")
        for field in command_keys - {"fire"}:
            number(command[field], where + "." + key + "." + field)
    expected_raw = response["tracking"] and response["should_shoot"]
    exact(row["raw_command"]["fire"], expected_raw, where + ".raw_command.fire")
    frame = request["frame"]
    if frame is not None:
        require(isinstance(frame, dict), where + ": frame must be an object or null")
        integer(frame["episode"], 0, where + ".frame.episode")
        fid, exposure = frame["frame_id"], frame["exposure_timestamp_ns"]
        require(type(fid) is int and fid >= 0 and type(exposure) is int and 0 <= exposure <= ns,
                where + ": invalid payload frame/exposure clock")
        integer(exposure, fid * 12_500_000, where + ".frame.capture_grid")
    result_time = response.get("result_exposure_time_s")
    if result_time is not None:
        require(0 <= number(result_time, where + ".result_exposure_time_s") <= ns / 1e9 + 1e-9,
                where + ": invalid result exposure time")
    return {
        "control_ns": ns,
        "source_frame_id": frame["frame_id"] if frame else None,
        "exposure_ns": frame["exposure_timestamp_ns"] if frame else None,
        "result_exposure_time_s": result_time,
    }


def _referee_scope(events, steps):
    """Check continuous-step evidence and exclude unmodelled safety causes."""
    allowed = {"reset", "presence", "fire", "impact", "death", "respawn", "coins_periodic", "coins_catchup"}
    fires, presence, resets = [], [], []
    previous_ns = 0
    for index, event in enumerate(events):
        integer(event["sequence"], index, f"referee[{index}].sequence")
        integer(event["episode"], 0, f"referee[{index}].episode")
        t = number(event["sim_time"], f"referee[{index}].sim_time")
        ns = round(t * 1e9)
        require(0 <= ns <= steps * STEP_NS and ns >= previous_ns,
                f"referee[{index}]: time outside run or out of order")
        previous_ns = ns
        kind = event["type"]
        require(kind in allowed, "unsupported referee state/event: " + str(kind))
        if kind == "reset":
            resets.append(index)
            integer(ns, 0, "referee reset clock")
        elif kind == "presence":
            require(event["supply"] == [] and event["control"] == [],
                    "non-nominal supply/control presence is outside this audit")
            presence.append(ns)
        elif kind == "fire":
            require(event["robot_id"] == "red_sentry" and event["caliber"] == "17mm",
                    "target/unsupported shooter fired")
            fires.append(event)
        elif kind == "impact":
            require(event["shooter_id"] == "red_sentry" and event["target_id"] in (None, "blue_infantry"),
                    "unsupported shooter/own-target impact")
        elif kind in ("death", "respawn"):
            require(event["robot_id"] == "blue_infantry", "own death/respawn is outside this nominal audit")
    exact(resets, [0], "referee reset coverage")
    # AuditedJudge receives one initial presence; MatchSimulation.step receives
    # another at step zero and then one for every subsequent physics step.
    exact(presence, [0] + [step * STEP_NS for step in range(steps)], "referee physics-step presence coverage")
    return fires


def audit_records(records):
    """Audit detached records (also useful for in-memory adversarial tests).

    Missing keys, unexpected types, or unsupported nominal assumptions fail
    closed. This function does not alter any input records.
    """
    try:
        return _audit_records(records)
    except FireArchiveError:
        raise
    except (KeyError, TypeError, IndexError, AttributeError, OverflowError, ValueError) as exc:
        raise FireArchiveError(f"incomplete or malformed fire archive: {exc}") from exc


def _audit_records(records):
    require(isinstance(records, dict) and set(records) == set(FILES), "archive record groups missing or extra")
    case, summary, provenance = (records[key] for key in ("case", "summary", "provenance"))
    actors, transport, attempts, launches, referee = (
        records[key] for key in ("actors", "transport", "attempts", "launches", "referee"))
    for key in ("actors", "transport", "attempts", "launches", "referee"):
        require(type(records[key]) is list, key + ": expected complete ordered list")
    require(summary["status"] == "completed", "source/runner did not complete normally")
    require(summary["protocol_id"] in PROTOCOLS and summary["protocol_id"] == provenance["protocol_id"],
            "unsupported or inconsistent protocol")
    require(summary["adapter_identity"] == provenance["adapter_identity"] == "rmcs-sync-rebuild-v2",
            "unsupported source adapter")
    raw_case = dict(case)
    claimed = raw_case.pop("case_sha256")
    require(hashlib.sha256(json.dumps(raw_case, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest() == claimed,
            "case hash mismatch")
    require(summary["case_sha256"] == claimed and summary["pair_id"] == case["pair_id"], "summary case identity mismatch")
    exact(provenance["case"], case, "provenance.case")
    require(summary["variant"] == provenance["variant"], "source variant mismatch")
    require(case["dr_label"] == "none" and case["dr"] == NOMINAL_DR,
            "unsupported DR: only the declared nominal case is covered")
    for key in NOMINAL_DR:
        number(case["dr"][key], "case.dr." + key)
    for relative, expected_hash in SUPPORTED_IMPLEMENTATIONS.items():
        require(provenance["implementation_sha256"][relative] == expected_hash,
                "unsupported saved implementation: " + relative)
    start, end, steps = (_step(case[key], "case." + key) for key in ("warmup_s", "scoring_end_s", "settlement_end_s"))
    require(0 <= start < end < steps < 600_000, "unsupported scoring/settlement window or possible match terminal")
    # The registered cases have over three seconds after the scoring gate.
    require(steps - end >= 6000, "insufficient declared settlement interval")
    expected_control_count = len(range(0, steps, CONTROL_STEPS))
    require(len(actors) == expected_control_count, "actor control coverage incomplete/extra")
    integer(summary["source_calls"], expected_control_count, "summary.source_calls")
    near(summary["simulation_seconds"], steps / 2000, "summary.simulation_seconds", 1e-7)
    fires = _referee_scope(referee, steps)
    queue = _queue_class()(delay_steps=DELAY_STEPS, step_ns=STEP_NS)
    transport_index = attempt_index = launch_index = 0
    previous_reasons = None
    tracking = False
    heat, ammo, locked, last_fire_step = 0.0, 750, False, None
    successful_uids = []
    counts = dict(scoring_ticks=0, tracking_ticks=0, source_fire_ticks=0,
                  applied_fire_ticks=0, fire_without_tracking=0)
    feeder_not_ready = referee_rejected = safety_clear_count = discarded = 0
    ordinary_false_while_applied = 0
    actor_index = 0
    for step in range(steps):
        if step and step % 200 == 0:
            heat = max(0.0, heat - 3.0)
            if heat == 0:
                locked = False
        scoring = start <= step < end
        decision = payload = actor = None
        if step % CONTROL_STEPS == 0:
            actor = actors[actor_index]
            payload = _source(actor, actor_index, step)
            decision = actor["response"]["should_shoot"]
            tracking = actor["response"]["tracking"]
            integer(actor["own"]["ammo"], ammo, f"actor[{actor_index}].own.ammo")
            near(actor["own"]["heat"], heat, f"actor[{actor_index}].own.heat", 1e-8)
        reasons = ([] if tracking else ["no_tracking"]) + ([] if scoring else ["outside_scoring"])
        expected = queue.advance(step, decision, safe=not reasons, reasons=reasons, payload=payload)
        if decision is not None or expected["released_events"] or reasons != previous_reasons:
            require(transport_index < len(transport), f"transport[{transport_index}]: missing expected event at step {step}")
            exact(transport[transport_index], expected, f"transport[{transport_index}]")
            transport_index += 1
        previous_reasons = reasons
        if expected["discarded_pending_count"]:
            safety_clear_count += 1
            discarded += expected["discarded_pending_count"]
        if actor is not None:
            where = f"actor[{actor_index}]"
            exact(actor["audit"]["fire_transport"], expected, where + ".audit.fire_transport")
            exact(actor["audit"]["scoring_window_gate"], scoring, where + ".audit.scoring_window_gate")
            exact(actor["audit"]["applied_fire"], expected["applied_level"], where + ".audit.applied_fire")
            exact(actor["command"]["fire"], expected["applied_level"], where + ".command.fire")
            if scoring:
                counts["scoring_ticks"] += 1
                counts["tracking_ticks"] += tracking
                counts["source_fire_ticks"] += decision
                counts["applied_fire_ticks"] += expected["applied_level"]
                counts["fire_without_tracking"] += decision and not tracking
            actor_index += 1
        if not expected["applied_level"]:
            continue
        ordinary_false_while_applied += not expected["requested_level"]
        ready = last_fire_step is None or step - last_fire_step >= FEEDER_STEPS
        allowed = (not locked and ammo > 0) if ready else None
        launched = allowed is True
        uid = f"0:{launch_index}" if launched else None
        expected_attempt = dict(physics_step=step, time_ns=step * STEP_NS,
            source_request=expected["requested_level"], delayed_level=expected["delayed_level"],
            applied_level=expected["applied_level"], transport_event=expected["active_event"],
            feeder_ready=ready, referee_allowed=allowed, launched=launched, uid=uid)
        require(attempt_index < len(attempts), f"attempt[{attempt_index}]: missing applied=true physics step {step}")
        exact(attempts[attempt_index], expected_attempt, f"attempt[{attempt_index}]")
        attempt_index += 1
        if not ready:
            feeder_not_ready += 1
        elif not allowed:
            referee_rejected += 1
        if launched:
            heat += 10.0
            ammo -= 1
            locked = heat > 260
            require(heat < 360, "unsupported permanent overheat")
            last_fire_step = step
            require(launch_index < len(launches) and launch_index < len(fires),
                    f"launch[{launch_index}]: successful attempt lacks launch/referee fire")
            launch, fire = launches[launch_index], fires[launch_index]
            for key, value in (("uid", uid), ("physics_step", step), ("launch_ns", step * STEP_NS),
                               ("transport_event", expected["active_event"])):
                exact(launch[key], value, f"launch[{launch_index}]." + key)
            near(launch["time_s"], step / 2000, f"launch[{launch_index}].time_s", 1e-12)
            exact(fire["projectile_uid"], uid, f"referee fire[{launch_index}].projectile_uid")
            near(fire["sim_time"], step / 2000, f"referee fire[{launch_index}].sim_time", 1e-9)
            integer(fire["ammo"], ammo, f"referee fire[{launch_index}].ammo")
            near(fire["heat"], heat, f"referee fire[{launch_index}].heat", 1e-8)
            successful_uids.append(uid)
            launch_index += 1
    require(transport_index == len(transport), "extra/duplicate/reordered transport events")
    require(attempt_index == len(attempts), "extra/duplicate/reordered fire attempts")
    require(launch_index == len(launches) == len(fires), "extra/duplicate/reordered launch or referee fire UID")
    terminal = queue.snapshot()
    require(not terminal["applied_level"] and terminal["pending_count"] == 0 and terminal["active_event"] is None,
            "queue is not cleared at the actual final physics step")
    for key, value in counts.items():
        # Runner Counter may omit keys never touched; nonzero expected counts
        # must be present, and a present zero is still validated strictly.
        integer(summary["counts"].get(key, 0), value, "summary.counts." + key)
    return {
        "schema": "complete-nominal-fire-archive-audit-v1",
        "status": "complete_declared_fire_archive_checks_passed",
        "case": case["pair_id"],
        "scope": "Complete saved-record coverage under the pinned declared queue and nominal feeder/heat contract; no native, renderer, or independent physics qualification.",
        "physics_steps_replayed": steps,
        "control_rows_verified": actor_index,
        "transport_events_verified": transport_index,
        "applied_true_physics_steps": attempt_index,
        "attempt_rows_verified": attempt_index,
        "feeder_not_ready_attempts": feeder_not_ready,
        "feeder_ready_referee_rejected_attempts": referee_rejected,
        "successful_launches_verified": launch_index,
        "successful_uids": successful_uids,
        "ordinary_false_while_delayed_true_steps": ordinary_false_while_applied,
        "safety_clear_events_with_pending": safety_clear_count,
        "discarded_pending_events": discarded,
        "referee_presence_rows_verified": steps + 1,
        "recomputed_control_counts": counts,
        "final_physics_step": steps - 1,
        "final_pending_count": terminal["pending_count"],
        "declared_queue_sha256": SUPPORTED_IMPLEMENTATIONS["timing_revision/fire_level_delay.py"],
        "supported_safety_reasons": ["no_tracking", "outside_scoring"],
    }


def audit(episode_dir):
    """Return a passing report, or raise FireArchiveError. Never writes files."""
    records, hashes = load_archive(episode_dir)
    report = audit_records(records)
    report["file_sha256"] = hashes
    report["episode"] = Path(episode_dir).name
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", nargs="+", type=Path)
    args = parser.parse_args()
    try:
        result = {"episodes": [audit(path) for path in args.episode]}
    except (FireArchiveError, OSError) as exc:
        print(json.dumps({"status": "FAILED", "error": str(exc)}, ensure_ascii=False), file=sys.stderr)
        return 1
    print(json.dumps(result, ensure_ascii=False, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
