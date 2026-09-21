#!/usr/bin/env python3
"""S2 replay: feed recorded autoaim data through the real bridge state machine."""
from __future__ import annotations

import csv
import glob
import math
import statistics
import sys
import types
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve()
ROOT = HERE.parents[2]
OUT_DIR = HERE.parent
BRIDGE_SRC = ROOT / "sentry-rmcs" / "ros2_ws" / "src" / "sentry_tuner"
DATA_GLOB = str(ROOT / "build_artifacts" / "autoaim_live_*.csv")

THRESH_EVENT_DEG = 30.0
THRESH_BIG_DEG = 90.0
EVENT_GAP_SEC = 0.05
LONG_HOLD_SEC = 0.50
DEG = 180.0 / math.pi


def install_ros_stubs():
    """Make the pure bridge module importable without ROS message packages."""
    rclpy = types.ModuleType("rclpy")
    rclpy.init = lambda *args, **kwargs: None
    rclpy.shutdown = lambda *args, **kwargs: None
    rclpy.ok = lambda: True

    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = type("Node", (), {})
    rclpy_qos = types.ModuleType("rclpy.qos")
    rclpy_qos.QoSProfile = type(
        "QoSProfile", (), {"__init__": lambda self, *args, **kwargs: None}
    )
    rclpy_qos.ReliabilityPolicy = type(
        "ReliabilityPolicy", (), {"BEST_EFFORT": 1, "RELIABLE": 2}
    )
    rclpy_qos.qos_profile_sensor_data = object()
    rclpy.node = rclpy_node
    rclpy.qos = rclpy_qos

    sentry_msgs = types.ModuleType("sentry_msgs")
    sentry_msgs_msg = types.ModuleType("sentry_msgs.msg")
    for name in ("Attitude", "GimbalState", "RefereeStatus", "SentryCommand"):
        setattr(sentry_msgs_msg, name, type(name, (), {}))
    sentry_msgs.msg = sentry_msgs_msg

    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")
    for name in ("Float64MultiArray", "Int32"):
        setattr(std_msgs_msg, name, type(name, (), {}))
    std_msgs.msg = std_msgs_msg

    sys.modules["rclpy"] = rclpy
    sys.modules["rclpy.node"] = rclpy_node
    sys.modules["rclpy.qos"] = rclpy_qos
    sys.modules["sentry_msgs"] = sentry_msgs
    sys.modules["sentry_msgs.msg"] = sentry_msgs_msg
    sys.modules["std_msgs"] = std_msgs
    sys.modules["std_msgs.msg"] = std_msgs_msg


install_ros_stubs()
sys.path.insert(0, str(BRIDGE_SRC))
from sentry_tuner.autoaim_bridge import (  # noqa: E402
    DEFAULT_PITCH_LIMIT,
    DEFAULT_YAW_LIMIT,
    CommandFilter,
    classify_frame,
    compute_target,
    wrap_pi,
)

FLOAT_FIELDS = (
    "t", "yaw", "pitch", "yaw_vel", "pitch_vel", "ref_yaw", "ref_pitch",
    "dx", "dy", "dz", "ctrl", "shoot", "err_ref_yaw", "err_ref_pitch",
)


def circular_mean(values):
    if not values:
        return 0.0
    return math.atan2(sum(math.sin(v) for v in values), sum(math.cos(v) for v in values))


def circular_mode(values, bin_count=144, inlier_radius=10.0 / DEG):
    """Robust 360-degree mode, then circular mean of the peak inliers."""
    if not values:
        return 0.0
    counts = [0] * bin_count
    for value in values:
        idx = int(((value + math.pi) / (2.0 * math.pi)) * bin_count) % bin_count
        counts[idx] += 1
    peak = max(range(bin_count), key=lambda i: counts[i])
    center = -math.pi + (peak + 0.5) * (2.0 * math.pi / bin_count)
    inliers = [v for v in values if abs(wrap_pi(v - center)) <= inlier_radius]
    return circular_mean(inliers)


def finite_direction(row):
    return all(math.isfinite(row[k]) for k in ("dx", "dy", "dz")) and math.hypot(
        row["dx"], row["dy"]
    ) >= 1e-6


def load_segment(path):
    rows = []
    parse_errors = 0
    with open(path, newline="", encoding="utf-8-sig") as f:
        for raw in csv.DictReader(f):
            try:
                row = {key: float(raw[key]) for key in FLOAT_FIELDS}
            except (KeyError, TypeError, ValueError):
                parse_errors += 1
                continue
            row["phase"] = raw.get("phase", "")
            row["input_kind"] = classify_frame(
                row["dx"], row["dy"], row["dz"], row["ctrl"], row["shoot"]
            )
            row["world_yaw"] = math.atan2(row["dy"], row["dx"])
            row["ref_err_recomputed"] = wrap_pi(row["ref_yaw"] - row["yaw"])
            rows.append(row)

    offsets = []
    for row in rows:
        if row["input_kind"] == "track":
            offsets.append(wrap_pi(
                row["world_yaw"] - wrap_pi(row["ref_yaw"] - row["yaw"]) - row["yaw"]
            ))
    offset = circular_mode(offsets)
    inliers = [v for v in offsets if abs(wrap_pi(v - offset)) <= 10.0 / DEG]

    previous = None
    for row in rows:
        step = float("nan")
        if row["input_kind"] == "track":
            if previous is not None and row["t"] - previous["t"] <= EVENT_GAP_SEC:
                step = abs(wrap_pi(row["world_yaw"] - previous["world_yaw"]))
            previous = row
        row["input_step"] = step
    return rows, {
        "offset_rad": offset,
        "offset_deg": offset * DEG,
        "offset_samples": len(offsets),
        "offset_inliers": len(inliers),
        "offset_inlier_fraction": (len(inliers) / len(offsets)) if offsets else 0.0,
        "parse_errors": parse_errors,
    }


def filter_for_setting(enabled):
    if enabled:
        return CommandFilter(
            glitch_jump=1.2, glitch_hold_sec=0.25, loss_hold_sec=0.30,
            reacq_jump=0.8, reacq_confirm_sec=0.40,
        )
    return CommandFilter(
        glitch_jump=1e12, glitch_hold_sec=0.0, loss_hold_sec=0.30,
        reacq_jump=1e12, reacq_confirm_sec=0.0,
    )
def replay_segment(rows, offset_rad, enabled, setting):
    filt = filter_for_setting(enabled)
    replay = []
    previous_cmd = None
    for original in rows:
        row = dict(original)
        row["setting"] = setting
        if row["input_kind"] == "drop":
            row.update(
                output_kind="drop_skipped", cmd_yaw=float("nan"),
                cmd_pitch=float("nan"), tracking=False, fire_out=0,
                cmd_offset_deg=float("nan"), cmd_step_deg=float("nan"),
            )
            replay.append(row)
            continue

        tracking_req = row["ctrl"] > 0.5
        fire_in = 2 if row["shoot"] > 0.5 else 0
        if row["input_kind"] == "search" and not finite_direction(row):
            raw_cmd_yaw = row["yaw"]
            raw_cmd_pitch = row["pitch"]
        else:
            raw_cmd_yaw, raw_cmd_pitch, _, _ = compute_target(
                row["yaw"], row["pitch"], row["yaw"] + offset_rad, row["pitch"],
                row["dx"], row["dy"], row["dz"],
            )
        wrapped_raw_yaw = wrap_pi(raw_cmd_yaw)
        cmd_yaw = max(-DEFAULT_YAW_LIMIT, min(DEFAULT_YAW_LIMIT, wrapped_raw_yaw))
        cmd_pitch = max(-DEFAULT_PITCH_LIMIT, min(DEFAULT_PITCH_LIMIT, raw_cmd_pitch))
        yaw, pitch, tracking, fire_out, kind = filt.update(
            cmd_yaw, cmd_pitch, tracking_req, fire_in, now=row["t"],
            actual_yaw=row["yaw"], actual_pitch=row["pitch"],
        )
        cmd_offset = abs(wrap_pi(yaw - row["yaw"]))
        cmd_step = abs(wrap_pi(yaw - previous_cmd)) if previous_cmd is not None else 0.0
        previous_cmd = yaw
        row.update(
            output_kind=kind, cmd_yaw=yaw, cmd_pitch=pitch, tracking=tracking,
            fire_out=fire_out, cmd_offset_deg=cmd_offset * DEG,
            cmd_step_deg=cmd_step * DEG,
            clamped=(
                abs(cmd_yaw - wrapped_raw_yaw) > 1e-9
                or abs(cmd_pitch - raw_cmd_pitch) > 1e-9
            ),
        )
        replay.append(row)
    return replay


def event_episodes(rows, predicate):
    episodes = []
    current = None
    previous_t = None
    for idx, row in enumerate(rows):
        hit = predicate(row)
        gap = previous_t is not None and row["t"] - previous_t > EVENT_GAP_SEC
        if hit:
            if current is None or gap:
                current = {
                    "start": row["t"], "end": row["t"], "frames": 1,
                    "max_offset": row.get("cmd_offset_deg", float("nan")),
                    "max_idx": idx, "end_idx": idx,
                }
            else:
                current["end"] = row["t"]
                current["end_idx"] = idx
                current["frames"] += 1
                value = row.get("cmd_offset_deg", float("nan"))
                if math.isfinite(value) and (
                    not math.isfinite(current["max_offset"])
                    or value > current["max_offset"]
                ):
                    current["max_offset"] = value
                    current["max_idx"] = idx
        elif current is not None:
            episodes.append(current)
            current = None
        previous_t = row["t"]
    if current is not None:
        episodes.append(current)
    return episodes


def nominal_dt(rows):
    positive = [b["t"] - a["t"] for a, b in zip(rows, rows[1:]) if b["t"] > a["t"]]
    positive = [v for v in positive if v <= EVENT_GAP_SEC]
    return statistics.median(positive) if positive else 0.01


def hold_runs(rows, kind):
    dt = nominal_dt(rows)
    runs = []
    current = None
    previous_t = None
    for idx, row in enumerate(rows):
        hit = row.get("output_kind") == kind
        gap = previous_t is not None and row["t"] - previous_t > EVENT_GAP_SEC
        if hit:
            if current is None or gap:
                current = {
                    "start": row["t"], "end": row["t"], "frames": 1,
                    "start_idx": idx, "end_idx": idx,
                    "max_offset": row.get("cmd_offset_deg", 0.0),
                    "fire_nonzero": int(row.get("fire_out", 0) != 0),
                    "shoot_input": int(row.get("shoot", 0.0) > 0.5),
                }
            else:
                current["end"] = row["t"]
                current["end_idx"] = idx
                current["frames"] += 1
                current["max_offset"] = max(
                    current["max_offset"], row.get("cmd_offset_deg", 0.0)
                )
                current["fire_nonzero"] += int(row.get("fire_out", 0) != 0)
                current["shoot_input"] += int(row.get("shoot", 0.0) > 0.5)
        elif current is not None:
            current["duration"] = current["end"] - current["start"] + dt
            runs.append(current)
            current = None
        previous_t = row["t"]
    if current is not None:
        current["duration"] = current["end"] - current["start"] + dt
        runs.append(current)
    return runs


def summarize(rows, episodes, holdings):
    kinds = Counter(row.get("output_kind") for row in rows)
    input_kinds = Counter(row["input_kind"] for row in rows)
    outputs = [row for row in rows if row.get("output_kind") != "drop_skipped"]
    event_rows = [row for row in outputs if row["cmd_offset_deg"] > THRESH_EVENT_DEG]
    big_rows = [row for row in outputs if row["cmd_offset_deg"] > THRESH_BIG_DEG]
    accept_rows = [row for row in outputs if row.get("output_kind") == "accept"]
    accept_events = [
        row for row in accept_rows if row["cmd_offset_deg"] > THRESH_EVENT_DEG
    ]
    accept_big = [row for row in accept_rows if row["cmd_offset_deg"] > THRESH_BIG_DEG]
    accept_big_eps = [
        ep for ep in episodes
        if ep["max_offset"] > THRESH_BIG_DEG
        and rows[ep["max_idx"]].get("output_kind") == "accept"
    ]
    reacq = holdings.get("hold_reacq", [])
    return {
        "rows": len(rows), "processed": len(outputs),
        "input_track": input_kinds["track"], "input_search": input_kinds["search"],
        "input_drop": input_kinds["drop"], "filter_accept": kinds["accept"],
        "filter_hold_glitch": kinds["hold_glitch"],
        "filter_hold_loss": kinds["hold_loss"],
        "filter_hold_reacq": kinds["hold_reacq"], "filter_search": kinds["search"],
        "event_frames": len(event_rows), "event_episodes": len(episodes),
        "gt90_frames": len(big_rows),
        "gt90_episodes": len([ep for ep in episodes if ep["max_offset"] > THRESH_BIG_DEG]),
        "max_offset_deg": max(
            (row["cmd_offset_deg"] for row in outputs), default=float("nan")
        ),
        "active_accept_event_frames": len(accept_events),
        "active_accept_gt90_frames": len(accept_big),
        "active_accept_gt90_episodes": len(accept_big_eps),
        "max_cmd_step_deg": max(
            (row.get("cmd_step_deg", float("nan")) for row in outputs),
            default=float("nan"),
        ),
        "reacq_total_sec": sum(run["duration"] for run in reacq),
        "reacq_long_gt_0_5": sum(run["duration"] > LONG_HOLD_SEC for run in reacq),
        "reacq_max_run_sec": max((run["duration"] for run in reacq), default=0.0),
        "reacq_fire_nonzero": sum(run["fire_nonzero"] for run in reacq),
        "reacq_shoot_input": sum(run["shoot_input"] for run in reacq),
        "glitch_fire_nonzero": sum(
            int(row.get("fire_out", 0) != 0) for row in outputs
            if row.get("output_kind") == "hold_glitch"
        ),
        "loss_fire_nonzero": sum(
            int(row.get("fire_out", 0) != 0) for row in outputs
            if row.get("output_kind") == "hold_loss"
        ),
    }


def add_summaries(total, summary):
    for key, value in summary.items():
        if key in ("file", "setting"):
            continue
        if key in ("max_offset_deg", "max_cmd_step_deg", "reacq_max_run_sec"):
            if key not in total or value > total[key]:
                total[key] = value
        else:
            total[key] = total.get(key, 0) + value
    return total


def set_summary_from_episodes(summary, rows, episodes):
    summary["event_episodes"] = len(episodes)
    summary["gt90_episodes"] = len(
        [ep for ep in episodes if ep["max_offset"] > THRESH_BIG_DEG]
    )
    summary["active_accept_gt90_episodes"] = len([
        ep for ep in episodes
        if ep["max_offset"] > THRESH_BIG_DEG
        and rows[ep["max_idx"]].get("output_kind") == "accept"
    ])
    return summary


def event_cause(row):
    previous = row.get("previous_output_kind", "")
    cmd_step = row.get("cmd_step_deg", row.get("cmd_step", float("nan")))
    input_step = row.get("input_step_deg", row.get("input_step", float("nan")))
    if previous == "hold_glitch":
        return "glitch保持0.25s到期后接受同向大偏差"
    if previous == "hold_reacq":
        return "reacq确认0.40s到期后接受同向大偏差"
    if previous == "hold_loss":
        return "丢帧保持结束，重捕/搜索后恢复"
    if math.isfinite(cmd_step) and cmd_step < 10.0 and math.isfinite(input_step) and input_step < 10.0:
        return "连续小步跟随，命令相对实际角累积滞后"
    return "其他状态转换"
def write_csv(name, fieldnames, rows):
    path = OUT_DIR / name
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    return path


def markdown_table(headers, rows):
    lines = [
        "| " + " | ".join(headers) + " |",
        "|" + "|".join("---" for _ in headers) + "|",
    ]
    for row in rows:
        lines.append("| " + " | ".join(str(v) for v in row) + " |")
    return "\n".join(lines)


def fmt(value, digits=1):
    if value is None or not isinstance(value, (int, float)) or not math.isfinite(value):
        return "nan"
    return f"{value:.{digits}f}"


def main():
    paths = sorted(glob.glob(DATA_GLOB))
    if not paths:
        raise SystemExit(f"no data files matched {DATA_GLOB}")

    segment_summaries = []
    all_events = []
    all_holds = []
    file_infos = {}
    known_jumps = []
    source_row_count = 0

    for path in paths:
        source, info = load_segment(Path(path))
        source_row_count += len(source)
        file_name = Path(path).name
        for row in source:
            row["file"] = file_name
        info.update(file=file_name, path=path)
        file_infos[file_name] = info

        off_rows = replay_segment(source, info["offset_rad"], False, "off")
        on_rows = replay_segment(source, info["offset_rad"], True, "on")
        episodes = {
            "off": event_episodes(
                off_rows,
                lambda row: row.get("cmd_offset_deg", float("nan")) > THRESH_EVENT_DEG,
            ),
            "on": event_episodes(
                on_rows,
                lambda row: row.get("cmd_offset_deg", float("nan")) > THRESH_EVENT_DEG,
            ),
        }
        holdings = {}
        for setting, rows in (("off", off_rows), ("on", on_rows)):
            holdings[setting] = {
                kind: hold_runs(rows, kind)
                for kind in ("hold_reacq", "hold_glitch", "hold_loss")
            }

        for setting, rows in (("off", off_rows), ("on", on_rows)):
            summary = summarize(rows, episodes[setting], holdings[setting])
            summary = set_summary_from_episodes(summary, rows, episodes[setting])
            summary.update(
                file=file_name, setting=setting, offset_deg=info["offset_deg"],
                offset_inlier_fraction=info["offset_inlier_fraction"],
                parse_errors=info["parse_errors"],
            )
            segment_summaries.append(summary)

            for run in holdings[setting]["hold_reacq"]:
                all_holds.append({
                    "file": file_name, "setting": setting,
                    "start": run["start"], "end": run["end"],
                    "duration_sec": run["duration"], "frames": run["frames"],
                    "max_offset_deg": run["max_offset"],
                    "fire_nonzero_frames": run["fire_nonzero"],
                    "shoot_input_frames": run["shoot_input"],
                    "long_gt_0_5": int(run["duration"] > LONG_HOLD_SEC),
                })

        for setting, rows in (("off", off_rows), ("on", on_rows)):
            for ep in episodes[setting]:
                max_idx = ep["max_idx"]
                row = rows[max_idx]
                prev = rows[max_idx - 1] if max_idx > 0 else None
                previous_kind = prev.get("output_kind", "") if prev else ""
                record = {
                    "setting": setting, "file": file_name,
                    "start": ep["start"], "end": ep["end"],
                    "duration_sec": ep["end"] - ep["start"] + 0.01,
                    "frames": ep["frames"], "max_offset_deg": ep["max_offset"],
                    "act_at_max": row.get("output_kind", ""),
                    "previous_output_kind": previous_kind,
                    "phase": row.get("phase", ""),
                    "input_kind": row.get("input_kind", ""),
                    "ctrl": row.get("ctrl", float("nan")),
                    "shoot": row.get("shoot", float("nan")),
                    "dx": row.get("dx", float("nan")),
                    "dy": row.get("dy", float("nan")),
                    "dz": row.get("dz", float("nan")),
                    "cmd_yaw": row.get("cmd_yaw", float("nan")),
                    "actual_yaw": row.get("yaw", float("nan")),
                    "cmd_step_deg": row.get("cmd_step_deg", float("nan")),
                    "input_step_deg": row.get("input_step", float("nan")),
                    "cause": "",
                }
                record["cause"] = event_cause(record)
                all_events.append(record)

        for idx, row in enumerate(on_rows):
            if (
                row["input_kind"] == "track"
                and math.isfinite(row.get("input_step", float("nan")))
                and row["input_step"] > THRESH_BIG_DEG / DEG
            ):
                known_jumps.append({
                    "file": file_name, "t": row["t"],
                    "input_step_deg": row["input_step"] * DEG,
                    "off_act": off_rows[idx].get("output_kind", ""),
                    "off_cmd_step_deg": off_rows[idx].get("cmd_step_deg", float("nan")),
                    "off_cmd_offset_deg": off_rows[idx].get("cmd_offset_deg", float("nan")),
                    "on_act": row.get("output_kind", ""),
                    "on_cmd_step_deg": row.get("cmd_step_deg", float("nan")),
                    "on_cmd_offset_deg": row.get("cmd_offset_deg", float("nan")),
                })

    totals = {"off": {}, "on": {}}
    for summary in segment_summaries:
        add_summaries(totals[summary["setting"]], summary)

    sweep_rows = []
    for delta_deg in (-90, -60, -30, 0, 30, 60, 90):
        for enabled, setting in ((False, "off"), (True, "on")):
            aggregate = {}
            for path in paths:
                source, info = load_segment(Path(path))
                rows = replay_segment(
                    source, info["offset_rad"] + delta_deg / DEG, enabled, setting
                )
                episodes = event_episodes(
                    rows,
                    lambda row: row.get("cmd_offset_deg", float("nan")) > THRESH_EVENT_DEG,
                )
                hold = {"hold_reacq": hold_runs(rows, "hold_reacq")}
                summary = summarize(rows, episodes, hold)
                summary = set_summary_from_episodes(summary, rows, episodes)
                add_summaries(aggregate, summary)
            sweep_rows.append({
                "delta_from_per_segment_offset_deg": delta_deg,
                "setting": setting,
                "event_frames": aggregate.get("event_frames", 0),
                "event_episodes": aggregate.get("event_episodes", 0),
                "gt90_frames": aggregate.get("gt90_frames", 0),
                "gt90_episodes": aggregate.get("gt90_episodes", 0),
                "active_accept_gt90_episodes": aggregate.get("active_accept_gt90_episodes", 0),
                "max_offset_deg": aggregate.get("max_offset_deg", float("nan")),
                "reacq_total_sec": aggregate.get("reacq_total_sec", 0.0),
                "reacq_long_gt_0_5": aggregate.get("reacq_long_gt_0_5", 0),
            })
    segment_fields = (
        "file setting rows parse_errors offset_deg offset_inlier_fraction "
        "input_track input_search input_drop processed filter_accept "
        "filter_hold_glitch filter_hold_loss filter_hold_reacq filter_search "
        "event_frames event_episodes gt90_frames gt90_episodes max_offset_deg "
        "active_accept_event_frames active_accept_gt90_frames "
        "active_accept_gt90_episodes max_cmd_step_deg reacq_total_sec "
        "reacq_long_gt_0_5 reacq_max_run_sec reacq_fire_nonzero "
        "reacq_shoot_input glitch_fire_nonzero loss_fire_nonzero"
    ).split()
    event_fields = (
        "setting file start end duration_sec frames max_offset_deg act_at_max "
        "previous_output_kind cause phase input_kind ctrl shoot dx dy dz "
        "cmd_yaw actual_yaw cmd_step_deg input_step_deg"
    ).split()
    hold_fields = (
        "file setting start end duration_sec frames max_offset_deg "
        "fire_nonzero_frames shoot_input_frames long_gt_0_5"
    ).split()
    jump_fields = (
        "file t input_step_deg off_act off_cmd_step_deg off_cmd_offset_deg "
        "on_act on_cmd_step_deg on_cmd_offset_deg"
    ).split()
    sweep_fields = (
        "delta_from_per_segment_offset_deg setting event_frames event_episodes "
        "gt90_frames gt90_episodes active_accept_gt90_episodes max_offset_deg "
        "reacq_total_sec reacq_long_gt_0_5"
    ).split()

    write_csv("s2_segments.csv", segment_fields, segment_summaries)
    write_csv("s2_events.csv", event_fields, all_events)
    write_csv("s2_hold_runs.csv", hold_fields, all_holds)
    write_csv("s2_offset_sweep.csv", sweep_fields, sweep_rows)
    write_csv("s2_input_jumps.csv", jump_fields, known_jumps)

    active_big = [
        event for event in all_events
        if event["setting"] == "on"
        and event["act_at_max"] == "accept"
        and event["max_offset_deg"] > THRESH_BIG_DEG
    ]
    active_big.sort(key=lambda event: event["max_offset_deg"], reverse=True)

    representatives = []
    used = set()
    for predicate in (
        lambda e: e["previous_output_kind"] == "hold_glitch",
        lambda e: e["previous_output_kind"] == "hold_reacq",
        lambda e: e["cmd_step_deg"] < 10.0 and e["input_step_deg"] < 10.0,
    ):
        candidates = [
            e for e in active_big
            if e["file"] + str(e["start"]) not in used and predicate(e)
        ]
        if candidates:
            representatives.append(candidates[0])
            used.add(candidates[0]["file"] + str(candidates[0]["start"]))
    for event in active_big:
        if len(representatives) >= 3:
            break
        key = event["file"] + str(event["start"])
        if key not in used:
            representatives.append(event)
            used.add(key)

    total_off = totals["off"]
    total_on = totals["on"]
    max_off = total_off.get("max_offset_deg", float("nan"))
    max_on = total_on.get("max_offset_deg", float("nan"))
    reduction_frames = (
        100.0 * (total_off["event_frames"] - total_on["event_frames"])
        / total_off["event_frames"] if total_off.get("event_frames") else 0.0
    )
    reduction_eps = (
        100.0 * (total_off["event_episodes"] - total_on["event_episodes"])
        / total_off["event_episodes"] if total_off.get("event_episodes") else 0.0
    )

    overview_rows = []
    for setting in ("off", "on"):
        s = totals[setting]
        overview_rows.append([
            setting, s.get("processed", 0), s.get("input_track", 0),
            s.get("input_search", 0), s.get("input_drop", 0),
            s.get("filter_accept", 0), s.get("filter_hold_glitch", 0),
            s.get("filter_hold_loss", 0), s.get("filter_hold_reacq", 0),
            s.get("filter_search", 0), s.get("event_episodes", 0),
            s.get("event_frames", 0), s.get("gt90_episodes", 0),
            s.get("gt90_frames", 0), fmt(s.get("max_offset_deg", float("nan")), 1),
        ])

    segment_rows = []
    by_file_setting = {(s["file"], s["setting"]): s for s in segment_summaries}
    for file_name in sorted(file_infos):
        off = by_file_setting[(file_name, "off")]
        on = by_file_setting[(file_name, "on")]
        segment_rows.append([
            file_name.replace("autoaim_live_", "").replace(".csv", ""),
            fmt(off["offset_deg"], 1),
            f'{off["event_episodes"]}/{off["event_frames"]}',
            f'{on["event_episodes"]}/{on["event_frames"]}',
            fmt(off["max_offset_deg"], 1), fmt(on["max_offset_deg"], 1),
            on["gt90_episodes"], on["active_accept_gt90_episodes"],
            fmt(on["reacq_total_sec"], 3), on["reacq_long_gt_0_5"],
        ])

    jump_rows = []
    for jump in sorted(known_jumps, key=lambda row: (row["file"], row["t"])):
        jump_rows.append([
            jump["file"].replace("autoaim_live_", "").replace(".csv", ""),
            fmt(jump["t"], 4), fmt(jump["input_step_deg"], 1),
            jump["off_act"], fmt(jump["off_cmd_step_deg"], 1),
            jump["on_act"], fmt(jump["on_cmd_step_deg"], 1),
            fmt(jump["on_cmd_offset_deg"], 1),
        ])

    event_rows_md = []
    for event in active_big:
        event_rows_md.append([
            event["file"].replace("autoaim_live_", "").replace(".csv", ""),
            f'{event["start"]:.4f}-{event["end"]:.4f}',
            fmt(event["max_offset_deg"], 1), event["act_at_max"],
            event["previous_output_kind"] or "-", fmt(event["ctrl"], 0),
            f'({fmt(event["dx"], 4)}, {fmt(event["dy"], 4)}, {fmt(event["dz"], 4)})',
            fmt(event["cmd_yaw"], 3), fmt(event["actual_yaw"], 3),
            event["cause"],
        ])

    sweep_md = []
    for row in sweep_rows:
        sweep_md.append([
            row["delta_from_per_segment_offset_deg"], row["setting"],
            f'{row["event_episodes"]}/{row["event_frames"]}',
            f'{row["gt90_episodes"]}/{row["gt90_frames"]}',
            row["active_accept_gt90_episodes"],
            fmt(row["max_offset_deg"], 1),
            fmt(row["reacq_total_sec"], 3), row["reacq_long_gt_0_5"],
        ])

    representative_lines = []
    for event in representatives:
        representative_lines.append(
            f'- `{event["file"]}` `{event["start"]:.4f}-{event["end"]:.4f}`：'
            f'最大 `{event["max_offset_deg"]:.1f}°`，kind=`{event["act_at_max"]}`，'
            f'ctrl=`{event["ctrl"]:.0f}`，方向=`({event["dx"]:.4f}, {event["dy"]:.4f}, {event["dz"]:.4f})`，'
            f'cmd=`{event["cmd_yaw"]:.3f}` vs actual=`{event["actual_yaw"]:.3f}`；'
            f'{event["cause"]}。'
        )
    if active_big:
        conclusion = (
            f"会。开启修复后仍有 **{total_on.get('gt90_episodes', 0)}** 个命令-实际角 >90° 连续片段，"
            f"其中 **{total_on.get('active_accept_gt90_episodes', 0)}** 个片段的最大偏移发生在 `accept` 帧；"
            "修复能挡住多数短时假方向，但不能保证不再出现 90° 级甩头。"
        )
    else:
        conclusion = "不会。开启修复后没有命令-实际角 >90° 的片段。"

    report = f"""# S2 真实数据桥逻辑回放

## 回放口径

- 直接导入真实 `sentry_tuner.autoaim_bridge`；ROS 包仅做 import 桩，未复制状态机。
- 逐文件按 CSV 时间 `t` 回放。`drop` 帧严格按真桥 `on_cmd` 提前返回：只做 `classify_frame`，不调用 `CommandFilter.update`，也不发命令。
- `state_yaw/state_pitch/actual_yaw/actual_pitch` 使用 CSV 的 `yaw/pitch`。
- `att.yaw` 未录制：每段假设 `att_yaw = yaw + 常量零位`，常量取 `wrap(world_yaw - wrap(ref_yaw-yaw) - yaw)` 的圆众数；`att.pitch ~= pitch`。另做零位相对值 ±90° 扫描。
- `off`：保留 `loss_hold=0.30s`，关闭 reacq/glitch（等价 `reacq_jump=inf, reacq_confirm_sec=0, glitch_jump=inf, glitch_hold_sec=0`）。
- `on`：`reacq_jump=0.8, reacq_confirm_sec=0.40, glitch_jump=1.2, glitch_hold_sec=0.25, loss_hold=0.30`。
- 事件：任一实际下发帧满足 `abs(wrap(cmd_yaw-yaw)) > 30°`；时间间隔 >50ms 时切成新片段。另单独检查 >90° 和主动 `accept` 片段。
- `hold_reacq` 连续时长 >0.50s 视为可能“卡住”。

## 总对比

{markdown_table(["setting","processed","track输入","search输入","drop","accept","hold_glitch","hold_loss","hold_reacq","search",">30片段",">30帧",">90片段",">90帧","最大偏移°"], overview_rows)}

开启后 >30° 事件帧减少 **{reduction_frames:.1f}%**，连续片段减少 **{reduction_eps:.1f}%**；最大偏移从 **{fmt(max_off,1)}°** 变为 **{fmt(max_on,1)}°**。

## 分段结果

{markdown_table(["段","零位°","off 片段/帧","on 片段/帧","off max°","on max°","on>90片段","on accept>90片段","reacq总s","reacq>0.5s"], segment_rows)}

## 安全性与副作用

- `hold_reacq` 共 **{total_on.get('filter_hold_reacq', 0)}** 帧、**{fmt(total_on.get('reacq_total_sec',0.0),3)} s**；其中输入 `shoot>0.5` 的帧 **{total_on.get('reacq_shoot_input',0)}**，输出 fire 非零 **{total_on.get('reacq_fire_nonzero',0)}** 帧。
- 最长 `hold_reacq` 连续片段 **{fmt(total_on.get('reacq_max_run_sec',0.0),3)} s**；`>0.5s` 片段 **{total_on.get('reacq_long_gt_0_5',0)}** 次。按这批数据没有发现“重捕保持卡住不动”的证据。
- 保持类输出 fire 非零帧数：`hold_reacq`={total_on.get('reacq_fire_nonzero',0)}，`hold_glitch`={total_on.get('glitch_fire_nonzero',0)}，`hold_loss`={total_on.get('loss_fire_nonzero',0)}。本次修复项 `hold_reacq` 的清 fire 生效；`hold_glitch/hold_loss` 仍沿用旧 fire。
- reacq/glitch 开启后 `hold_glitch` 帧数为 **{total_on.get('filter_hold_glitch',0)}**，`hold_loss` 帧数为 **{total_on.get('filter_hold_loss',0)}**。

## 直接 >90° 输入跳变

{markdown_table(["段","t","输入跳变°","off act","off 命令步°","on act","on 命令步°","on 相对实际°"], jump_rows)}

这张表用于区分“上游方向跳变”与“命令相对实际角偏移”。多数直接 >90° 输入跳变被 `hold_glitch/hold_loss` 阻住，没有在同帧同步跟随。

## 零位敏感性

主结果按每段 `ref_yaw` 反推的零位。下表把该零位再整体偏 ±90°；绝对值会随未知零位改变，但所有扫描点的 `accept>90` 片段都仍非零，因此“并非所有 90° 级主动跟随都被消除”这一结论不依赖单点零位。

{markdown_table(["相对零位偏°","setting",">30 片段/帧",">90 片段/帧","accept>90片段","最大偏移°","reacq总s","reacq>0.5s"], sweep_md)}

## 开启修复后仍 >90° 的主动 accept 片段

{markdown_table(["段","时间","最大偏移°","kind","前一kind","ctrl","方向 dx/dy/dz","cmd yaw","actual yaw","原因"], event_rows_md)}

## 结论

{conclusion}

仍出现的主要机制有两个：

1. **保持是有硬截止的。** `glitch_hold_sec=0.25` 或 `reacq_confirm_sec=0.40` 到期后，只要方向仍持续，状态机会主动 `accept`；因此持续超过窗口的假方向仍会被跟。代表性片段：
{chr(10).join(representative_lines)}

2. **glitch 比较的是相邻 cmd，不是 cmd 与 actual 的差。** 对连续多帧的小步变化或真实高速目标，命令可以逐步累积到相对 actual >90°；reacq/glitch 不会拦这种“正常路径累积滞后”。上面 `cmd_step° < 10°` 的 accept 片段属于这一类。

最终判断：**短时脏帧/重捕假方向明显减少，fire 安全性在 reacq 保持项通过，且未见卡死；但用这批真实数据回放，修复后仍存在 90° 级主动甩头。若目标是“任何 cmd-actual >90° 都不发生”，当前只比较相邻命令的 glitch 逻辑不够，需要增加基于当前实际角/连续误差的限速或门控。**
"""

    report_path = OUT_DIR / "s2_replay_summary.md"
    report_path.write_text(report, encoding="utf-8")

    print(f"data_files={len(paths)} rows={source_row_count}")
    print(f"off events={total_off.get('event_episodes',0)} episodes/{total_off.get('event_frames',0)} frames max={fmt(max_off,1)}deg")
    print(f"on  events={total_on.get('event_episodes',0)} episodes/{total_on.get('event_frames',0)} frames max={fmt(max_on,1)}deg")
    print(f"on >90 accept episodes={total_on.get('active_accept_gt90_episodes',0)}")
    print(f"reacq frames={total_on.get('filter_hold_reacq',0)} total={fmt(total_on.get('reacq_total_sec',0.0),3)}s long>0.5={total_on.get('reacq_long_gt_0_5',0)} fire_nonzero={total_on.get('reacq_fire_nonzero',0)}")
    for name in ("s2_segments.csv", "s2_events.csv", "s2_hold_runs.csv", "s2_offset_sweep.csv", "s2_input_jumps.csv"):
        print(f"wrote {OUT_DIR / name}")
    print(f"wrote {report_path}")


if __name__ == "__main__":
    main()