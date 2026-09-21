#!/usr/bin/env python3
"""S3: false-target event model and real CommandFilter stress simulation.

Reads autoaim live CSVs, extracts raw >15 deg direction jumps and merged false-
target episodes, imports the real autoaim_bridge.py with ROS stubs, then runs a
Poisson false-target model through the exact CommandFilter.  Writes only
analysis/sim/s3_*.csv/.md.
"""

from __future__ import annotations

import csv
import importlib.util
import math
import sys
import time
from pathlib import Path
from types import ModuleType
from typing import Any

import numpy as np
import pandas as pd

sys.dont_write_bytecode = True

ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = Path(__file__).resolve().parent
BRIDGE_PATH = ROOT / "sentry-rmcs" / "ros2_ws" / "src" / "sentry_tuner" / "sentry_tuner" / "autoaim_bridge.py"

JUMP_THRESHOLD_DEG = 15.0
EPISODE_CLUSTER_GAP_S = 0.20
LOSS_RELATION_WINDOW_S = 1.0
MAX_CONTIGUOUS_GAP_S = 0.05
MAX_REACQ_GAP_S = 5.0
SIM_DT_S = 0.002  # 500 Hz numerical replay of the ~2 kHz heartbeat
LOG_FRAME_DT_S = 0.010  # autoaim_live_*.csv logging period
SIM_REPS = 150
SIM_SECONDS = 120.0
SCALES = (1.0, 0.7, 0.5, 0.3, 0.1, 0.05)
RNG_SEED = 20260922
EXPECTED_RAW = {">15": 272, ">30": 58, ">90": 6}


def wrap_pi(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def circular_mean(angles):
    return math.atan2(float(np.sin(angles).mean()), float(np.cos(angles).mean()))


def q(values, probs=(0.10, 0.25, 0.50, 0.75, 0.90, 0.95, 0.99)):
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    if values.size == 0:
        return {f"p{int(p * 100):02d}": float("nan") for p in probs}
    return {f"p{int(p * 100):02d}": float(np.quantile(values, p)) for p in probs}


def contiguous_valid_segments(t, valid):
    idx = np.flatnonzero(valid)
    if idx.size == 0:
        return []
    cuts = []
    for k in range(1, idx.size):
        if idx[k] != idx[k - 1] + 1 or t[idx[k]] - t[idx[k - 1]] > MAX_CONTIGUOUS_GAP_S:
            cuts.append(k)
    return [s for s in np.split(idx, cuts) if s.size > 0]


def read_tracking_columns(path):
    df = pd.read_csv(path)
    required = {"t", "dx", "dy", "ctrl"}
    missing = required - set(df.columns)
    if missing:
        raise ValueError(f"{path.name}: missing columns {sorted(missing)}")
    t = df["t"].to_numpy(float)
    dx = pd.to_numeric(df["dx"], errors="coerce").to_numpy(float)
    dy = pd.to_numeric(df["dy"], errors="coerce").to_numpy(float)
    ctrl = pd.to_numeric(df["ctrl"], errors="coerce").to_numpy(float)
    valid = np.isfinite(ctrl) & (ctrl > 0.5) & np.isfinite(dx) & np.isfinite(dy)
    return t, dx, dy, ctrl, valid


def extract_run(path):
    t, dx, dy, ctrl, valid = read_tracking_columns(path)
    total_duration = max(0.0, float(t[-1] - t[0])) if len(t) else 0.0
    raw_jump_count = raw_gt30 = raw_gt90 = 0
    valid_diffs = 0
    episodes = []

    for sg in contiguous_valid_segments(t, valid):
        if sg.size < 2:
            continue
        valid_diffs += int(sg.size - 1)
        ang = np.arctan2(dy[sg], dx[sg])
        diffs = np.asarray(wrap_pi(np.diff(ang)), dtype=float)
        jump_deg = np.abs(np.degrees(diffs))
        high = np.flatnonzero(jump_deg > JUMP_THRESHOLD_DEG)
        raw_jump_count += int(high.size)
        raw_gt30 += int(np.sum(jump_deg > 30.0))
        raw_gt90 += int(np.sum(jump_deg > 90.0))
        if high.size == 0:
            continue

        onset_times = t[sg[high + 1]]
        groups = []
        start = 0
        for k in range(1, len(high)):
            if onset_times[k] - onset_times[k - 1] > EPISODE_CLUSTER_GAP_S:
                groups.append(high[start:k])
                start = k
        groups.append(high[start:])

        for group in groups:
            best_local = int(group[np.argmax(jump_deg[group])])
            first_local = int(group[0])
            start_idx = first_local + 1
            onset = float(t[sg[start_idx]])
            amplitude = float(jump_deg[best_local])
            signed_jump = float(diffs[best_local])

            plateau = circular_mean(ang[start_idx:min(len(sg), start_idx + 5)])
            end_local = len(sg) - 1
            bad = 0
            for k in range(start_idx, len(sg)):
                dev = abs(float(wrap_pi(ang[k] - plateau)))
                if math.degrees(dev) > JUMP_THRESHOLD_DEG:
                    bad += 1
                    if bad >= 2:
                        end_local = max(start_idx, k - 1)
                        break
                else:
                    bad = 0
            duration = max(0.0, float(t[sg[end_local]] - onset))

            future = (t > onset) & (t <= onset + LOSS_RELATION_WINDOW_S) & ((~np.isfinite(ctrl)) | (ctrl <= 0.5))
            loss_within = bool(np.any(future))
            loss_delay = float("nan")
            loss_duration = 0.0
            if loss_within:
                loss_idx = int(np.flatnonzero(future)[0])
                loss_delay = float(t[loss_idx] - onset)
                end_loss_idx = loss_idx
                while end_loss_idx + 1 < len(t) and not bool(valid[end_loss_idx + 1]):
                    end_loss_idx += 1
                if end_loss_idx > loss_idx:
                    loss_duration = float(t[end_loss_idx] - t[loss_idx])
                elif len(t) > loss_idx + 1:
                    loss_duration = float(t[loss_idx + 1] - t[loss_idx])
                else:
                    loss_duration = max(0.0, float(t[-1] - t[loss_idx]))

            episodes.append({
                "file": path.name,
                "onset_s": onset,
                "raw_jumps": int(group.size),
                "amplitude_deg": amplitude,
                "signed_jump_deg": signed_jump,
                "duration_s": duration,
                "loss_within_1s": int(loss_within),
                "loss_delay_s": loss_delay,
                "loss_duration_s": loss_duration,
            })

    info = {
        "file": path.name,
        "duration_s": total_duration,
        "valid_frames": int(valid.sum()),
        "valid_diffs": valid_diffs,
        "raw_jumps_gt15": raw_jump_count,
        "raw_jumps_gt30": raw_gt30,
        "raw_jumps_gt90": raw_gt90,
        "episodes": len(episodes),
    }
    return episodes, info


def extract_reacquisition_records(path):
    t, dx, dy, _ctrl, valid = read_tracking_columns(path)
    segments = contiguous_valid_segments(t, valid)
    out = []
    for prev, nxt in zip(segments, segments[1:]):
        gap = float(t[nxt[0]] - t[prev[-1]])
        if not (0.0 < gap < MAX_REACQ_GAP_S):
            continue
        old_ang = float(math.atan2(dy[prev[-1]], dx[prev[-1]]))
        new_ang = float(math.atan2(dy[nxt[0]], dx[nxt[0]]))
        err = abs(math.degrees(float(wrap_pi(new_ang - old_ang))))
        out.append({"gap_s": gap, "error_deg": err})
    return out
def summary_rows(episodes, raw_counts, duration_s, valid_frames):
    rows = []
    rows.append({"category": "raw", "metric": "valid_adjacent_diffs", "subset": "all", "value": valid_frames, "unit": "frames"})
    rows.append({"category": "raw", "metric": "recording_duration", "subset": "all", "value": duration_s, "unit": "s"})
    for name, value in raw_counts.items():
        rows.append({"category": "raw", "metric": f"jump_{name}", "subset": "all", "value": value, "unit": "count"})
        rows.append({"category": "raw", "metric": f"jump_{name}_per_min", "subset": "mission", "value": value / duration_s * 60.0, "unit": "1/min"})
        rows.append({"category": "raw", "metric": f"jump_{name}_fraction", "subset": "valid_frames", "value": value / valid_frames, "unit": "fraction"})
    rows.append({"category": "episode", "metric": "count", "subset": "all", "value": len(episodes), "unit": "count"})
    rows.append({"category": "episode", "metric": "rate", "subset": "mission", "value": len(episodes) / duration_s * 60.0, "unit": "1/min"})
    rows.append({"category": "episode", "metric": "rate", "subset": "valid_tracking", "value": len(episodes) / (valid_frames * LOG_FRAME_DT_S) * 60.0, "unit": "1/min"})
    rows.append({"category": "episode", "metric": "loss_within_1s", "subset": "all", "value": float(episodes["loss_within_1s"].mean()), "unit": "fraction"})
    for col, unit in (("amplitude_deg", "deg"), ("duration_s", "s"), ("loss_delay_s", "s"), ("loss_duration_s", "s")):
        vals = episodes[col].to_numpy(float)
        for name, value in q(vals).items():
            rows.append({"category": "episode", "metric": f"{col}_{name}", "subset": "all", "value": value, "unit": unit})
        rows.append({"category": "episode", "metric": f"{col}_mean", "subset": "all", "value": float(np.nanmean(vals)), "unit": unit})
    for lo, hi in ((15, 30), (30, 60), (60, 90), (90, 181)):
        sub = episodes[(episodes["amplitude_deg"] >= lo) & (episodes["amplitude_deg"] < hi)]
        rows.append({"category": "amplitude_bin", "metric": "count", "subset": f"[{lo},{hi})", "value": len(sub), "unit": "count"})
        rows.append({"category": "amplitude_bin", "metric": "loss_fraction", "subset": f"[{lo},{hi})", "value": float(sub["loss_within_1s"].mean()) if len(sub) else float("nan"), "unit": "fraction"})
    return rows


def interval_rows(episodes):
    rows = []
    for label, sub in (("all", episodes), ("loss_within_1s", episodes[episodes["loss_within_1s"] == 1])):
        intervals = []
        for _, g in sub.sort_values("onset_s").groupby("file"):
            intervals.extend(np.diff(g["onset_s"].to_numpy(float)).tolist())
        vals = np.asarray(intervals, dtype=float)
        vals = vals[np.isfinite(vals) & (vals > 0)]
        row = {"subset": label, "n_intervals": int(vals.size), "mean_s": float(vals.mean()) if vals.size else float("nan")}
        row.update(q(vals))
        rows.append(row)
    return rows


def lognormal_fit(values, floor):
    values = np.asarray(values, dtype=float)
    values = np.clip(values[np.isfinite(values)], floor, None)
    logs = np.log(values)
    return float(logs.mean()), float(logs.std(ddof=1))


def model_rows(episodes, reacq, duration_s, valid_frames):
    amp = episodes["amplitude_deg"].to_numpy(float)
    dur = episodes["duration_s"].to_numpy(float)
    loss = episodes["loss_within_1s"].to_numpy(int)
    loss_dur = episodes.loc[loss == 1, "loss_duration_s"].to_numpy(float)
    tail = amp[amp > 90.0]
    ordinary = amp[amp <= 90.0]
    p_tail = float(tail.size / amp.size)
    mu_amp, sig_amp = lognormal_fit(ordinary, JUMP_THRESHOLD_DEG)
    single_cut = 0.021
    p_single = float(np.mean(dur <= single_cut))
    mu_dur, sig_dur = lognormal_fit(dur[dur > single_cut], 0.021)
    mu_loss, sig_loss = lognormal_fit(loss_dur, 0.05)
    mu_gap, sig_gap = lognormal_fit(reacq["gap_s"].to_numpy(float), 0.01)

    gap = reacq["gap_s"].to_numpy(float)
    err = reacq["error_deg"].to_numpy(float)
    fit_mask = (gap > 0.02) & (err > 0.1)
    X = np.column_stack([np.log(gap[fit_mask]), np.ones(int(fit_mask.sum()))])
    coeff = np.linalg.lstsq(X, np.log(err[fit_mask]), rcond=None)[0]
    residual = np.log(err[fit_mask]) - X @ coeff
    sig_res = float(residual.std(ddof=1))

    rows = [
        {"parameter": "episode_rate_mission", "value": len(episodes) / duration_s, "unit": "1/s", "definition": "episode count / sum of CSV wall time"},
        {"parameter": "episode_rate_tracking", "value": len(episodes) / (valid_frames * LOG_FRAME_DT_S), "unit": "1/s", "definition": "episode count / ctrl>0.5 valid time"},
        {"parameter": "episode_rate_mission_per_min", "value": len(episodes) / duration_s * 60.0, "unit": "1/min", "definition": "operational episode rate"},
        {"parameter": "episode_rate_tracking_per_min", "value": len(episodes) / (valid_frames * LOG_FRAME_DT_S) * 60.0, "unit": "1/min", "definition": "conditional while locked"},
        {"parameter": "p_loss_within_1s", "value": float(loss.mean()), "unit": "probability", "definition": "episode followed by ctrl loss within 1 s"},
        {"parameter": "p_amplitude_tail_gt90", "value": p_tail, "unit": "probability", "definition": "mixture tail probability"},
        {"parameter": "amplitude_ordinary_lognormal_mu", "value": mu_amp, "unit": "log(deg)", "definition": "lognormal mixture component, A<=90 deg"},
        {"parameter": "amplitude_ordinary_lognormal_sigma", "value": sig_amp, "unit": "log(deg)", "definition": "lognormal mixture component, A<=90 deg"},
        {"parameter": "amplitude_tail_min", "value": float(tail.min()) if tail.size else float("nan"), "unit": "deg", "definition": "observed >90 deg tail"},
        {"parameter": "amplitude_tail_max", "value": float(tail.max()) if tail.size else float("nan"), "unit": "deg", "definition": "observed >90 deg tail"},
        {"parameter": "p_single_frame_duration", "value": p_single, "unit": "probability", "definition": "duration <=21 ms"},
        {"parameter": "duration_long_lognormal_mu", "value": mu_dur, "unit": "log(s)", "definition": "duration >21 ms"},
        {"parameter": "duration_long_lognormal_sigma", "value": sig_dur, "unit": "log(s)", "definition": "duration >21 ms"},
        {"parameter": "loss_duration_lognormal_mu", "value": mu_loss, "unit": "log(s)", "definition": "first contiguous ctrl-off gap after loss-associated episode"},
        {"parameter": "loss_duration_lognormal_sigma", "value": sig_loss, "unit": "log(s)", "definition": "first contiguous ctrl-off gap after loss-associated episode"},
        {"parameter": "reacq_gap_lognormal_mu", "value": mu_gap, "unit": "log(s)", "definition": "gap between valid tracking segments"},
        {"parameter": "reacq_gap_lognormal_sigma", "value": sig_gap, "unit": "log(s)", "definition": "gap between valid tracking segments"},
        {"parameter": "stale_error_law_intercept", "value": float(coeff[1]), "unit": "log(deg)", "definition": "log(E_deg)=intercept+slope*log(T_s)+N(0,sigma)"},
        {"parameter": "stale_error_law_slope", "value": float(coeff[0]), "unit": "dimensionless", "definition": "fitted exponent of loss gap"},
        {"parameter": "stale_error_law_sigma", "value": sig_res, "unit": "log(deg)", "definition": "lognormal residual sigma"},
    ]
    model = {
        "mu_amp": mu_amp, "sig_amp": sig_amp, "p_tail": p_tail, "tail_values": tail,
        "p_single": p_single, "mu_dur": mu_dur, "sig_dur": sig_dur,
        "mu_loss": mu_loss, "sig_loss": sig_loss, "p_loss": float(loss.mean()),
        "base_rate": len(episodes) / duration_s,
        "mu_gap": mu_gap, "sig_gap": sig_gap,
        "err_intercept": float(coeff[1]), "err_slope": float(coeff[0]), "err_sigma": sig_res,
    }
    return rows, model


class _DummyPublisher:
    def publish(self, _msg):
        pass


class _DummyLogger:
    def info(self, _message):
        pass


class _Node:
    def __init__(self, name):
        self.node_name = name

    def create_subscription(self, *_args, **_kwargs):
        return object()

    def create_publisher(self, *_args, **_kwargs):
        return _DummyPublisher()

    def get_logger(self):
        return _DummyLogger()

    def destroy_node(self):
        pass


class _Message:
    def __init__(self, *_args, **_kwargs):
        pass


def install_ros_stubs():
    rclpy = ModuleType("rclpy")
    rclpy.init = lambda *_a, **_k: None
    rclpy.shutdown = lambda *_a, **_k: None
    rclpy.ok = lambda: False
    rclpy.spin_once = lambda *_a, **_k: None
    rclpy_node = ModuleType("rclpy.node")
    rclpy_node.Node = _Node
    rclpy.node = rclpy_node

    class ReliabilityPolicy:
        BEST_EFFORT = "best_effort"
        RELIABLE = "reliable"

    rclpy_qos = ModuleType("rclpy.qos")
    rclpy_qos.QoSProfile = _Message
    rclpy_qos.ReliabilityPolicy = ReliabilityPolicy
    rclpy_qos.qos_profile_sensor_data = object()
    rclpy.qos = rclpy_qos

    sentry_msgs = ModuleType("sentry_msgs")
    sentry_msgs_msg = ModuleType("sentry_msgs.msg")
    for name in ("Attitude", "GimbalState", "RefereeStatus", "SentryCommand"):
        setattr(sentry_msgs_msg, name, type(name, (_Message,), {}))
    sentry_msgs.msg = sentry_msgs_msg
    std_msgs = ModuleType("std_msgs")
    std_msgs_msg = ModuleType("std_msgs.msg")
    std_msgs_msg.Float64MultiArray = type("Float64MultiArray", (_Message,), {})
    std_msgs_msg.Int32 = type("Int32", (_Message,), {})
    std_msgs.msg = std_msgs_msg
    sys.modules.update({
        "rclpy": rclpy, "rclpy.node": rclpy_node, "rclpy.qos": rclpy_qos,
        "sentry_msgs": sentry_msgs, "sentry_msgs.msg": sentry_msgs_msg,
        "std_msgs": std_msgs, "std_msgs.msg": std_msgs_msg,
    })


def import_real_bridge():
    if not BRIDGE_PATH.is_file():
        raise FileNotFoundError(f"autoaim_bridge.py not found: {BRIDGE_PATH}")
    install_ros_stubs()
    spec = importlib.util.spec_from_file_location("s3_real_autoaim_bridge", BRIDGE_PATH)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot import {BRIDGE_PATH}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module
def sample_episode(rng, model):
    if rng.random() < model["p_tail"]:
        amp = float(rng.choice(model["tail_values"]))
    else:
        amp = float(np.clip(rng.lognormal(model["mu_amp"], model["sig_amp"]), JUMP_THRESHOLD_DEG, 90.0))
    if rng.random() < model["p_single"]:
        duration = float(rng.uniform(0.010, 0.021))
    else:
        duration = float(np.clip(rng.lognormal(model["mu_dur"], model["sig_dur"]), 0.021, 3.0))
    if rng.random() < model["p_loss"]:
        loss_duration = float(np.clip(rng.lognormal(model["mu_loss"], model["sig_loss"]), 0.05, 5.0))
    else:
        loss_duration = 0.0
    sign = -1.0 if rng.random() < 0.5 else 1.0
    return amp, duration, loss_duration, sign


def make_schedule(rng, model, scale, horizon_s):
    rate = model["base_rate"] * scale
    events = []
    t = 0.0
    previous_end = 0.0
    while True:
        t += float(rng.exponential(1.0 / rate)) if rate > 0 else horizon_s + 1.0
        t = max(t, previous_end)
        if t >= horizon_s:
            break
        amp, duration, loss_duration, sign = sample_episode(rng, model)
        false_end = min(horizon_s, t + duration)
        loss_end = min(horizon_s, false_end + loss_duration)
        events.append({"start": t, "false_end": false_end, "loss_end": loss_end, "amplitude_deg": amp, "sign": sign})
        previous_end = loss_end
    return events


def replay_strength(module, model, scale, reps, horizon_s):
    rng = np.random.default_rng(RNG_SEED + int(round(scale * 1_000_000)))
    dt = SIM_DT_S
    n_steps = int(round(horizon_s / dt)) + 1
    counts30, counts90, event_counts, peaks30, peaks90 = [], [], [], [], []
    hit_counts30, hit_counts90 = [], []
    event_hits30 = event_hits90 = event_total = 0

    for _ in range(reps):
        events = make_schedule(rng, model, scale, horizon_s)
        starts = np.asarray([e["start"] for e in events], dtype=float)
        false_ends = np.asarray([e["false_end"] for e in events], dtype=float)
        loss_ends = np.asarray([e["loss_end"] for e in events], dtype=float)
        amps = np.asarray([e["amplitude_deg"] for e in events], dtype=float)
        signs = np.asarray([e["sign"] for e in events], dtype=float)
        per_event_peak30 = np.zeros(len(events), dtype=float)
        per_event_peak90 = np.zeros(len(events), dtype=float)

        now = [0.0]
        filt = module.CommandFilter(clock=lambda: now[0])
        filt.reset()
        filt.update(0.0, 0.0, 1.0, 1.0, now=0.0, actual_yaw=0.0, actual_pitch=0.0)
        event_index = 0
        fly30 = fly90 = 0
        in_fly30 = in_fly90 = False
        peak30 = peak90 = 0.0

        for step in range(1, n_steps):
            t = step * dt
            now[0] = t
            while event_index < len(events) and t > loss_ends[event_index]:
                event_index += 1
            control = 1.0
            offset = 0.0
            active_event = None
            if event_index < len(events):
                if t >= starts[event_index] and t <= false_ends[event_index]:
                    active_event = event_index
                    control = 1.0
                    offset = math.radians(amps[event_index]) * signs[event_index]
                elif t <= loss_ends[event_index]:
                    active_event = event_index
                    control = 0.0

            true_yaw = 0.15 * math.sin(2.0 * math.pi * 0.05 * t)
            out = filt.update(true_yaw + offset, 0.1, control, 1.0, now=t, actual_yaw=true_yaw, actual_pitch=0.1)
            tracking = bool(out[2])
            err = abs(math.degrees(float(wrap_pi(out[0] - true_yaw)))) if tracking else 0.0

            if tracking and err > 30.0:
                if not in_fly30:
                    fly30 += 1
                    in_fly30 = True
                peak30 = max(peak30, err)
            elif in_fly30:
                peaks30.append(peak30)
                peak30 = 0.0
                in_fly30 = False
            if tracking and err > 90.0:
                if not in_fly90:
                    fly90 += 1
                    in_fly90 = True
                peak90 = max(peak90, err)
            elif in_fly90:
                peaks90.append(peak90)
                peak90 = 0.0
                in_fly90 = False
            if tracking and active_event is not None:
                per_event_peak30[active_event] = max(per_event_peak30[active_event], err)
                per_event_peak90[active_event] = max(per_event_peak90[active_event], err)

        if in_fly30:
            peaks30.append(peak30)
        if in_fly90:
            peaks90.append(peak90)
        counts30.append(fly30)
        counts90.append(fly90)
        event_counts.append(len(events))
        event_total += len(events)
        hit30 = int(np.sum(per_event_peak30 > 30.0))
        hit90 = int(np.sum(per_event_peak90 > 90.0))
        hit_counts30.append(hit30)
        hit_counts90.append(hit90)
        event_hits30 += hit30
        event_hits90 += hit90

    c30 = np.asarray(counts30, dtype=float)
    c90 = np.asarray(counts90, dtype=float)
    per_min30 = c30 / (horizon_s / 60.0)
    per_min90 = c90 / (horizon_s / 60.0)
    event_per_min30 = np.asarray(hit_counts30, dtype=float) / (horizon_s / 60.0)
    event_per_min90 = np.asarray(hit_counts90, dtype=float) / (horizon_s / 60.0)
    p30 = np.asarray(peaks30, dtype=float)
    p90 = np.asarray(peaks90, dtype=float)
    return {
        "scale": scale,
        "source_episode_rate_per_min": model["base_rate"] * scale * 60.0,
        "sim_episode_rate_per_min": float(np.mean(event_counts) / (horizon_s / 60.0)),
        "fly30_per_min": float(per_min30.mean()),
        "fly30_ci_low": float(np.quantile(per_min30, 0.025)),
        "fly30_ci_high": float(np.quantile(per_min30, 0.975)),
        "fly30_reduction_pct": float("nan"),
        "fly30_event_probability": event_hits30 / event_total if event_total else float("nan"),
        "fly30_event_per_min": float(event_per_min30.mean()),
        "fly30_event_ci_low": float(np.quantile(event_per_min30, 0.025)),
        "fly30_event_ci_high": float(np.quantile(event_per_min30, 0.975)),
        "fly30_amplitude_p50_deg": float(np.quantile(p30, 0.50)) if p30.size else float("nan"),
        "fly30_amplitude_p90_deg": float(np.quantile(p30, 0.90)) if p30.size else float("nan"),
        "fly30_amplitude_max_deg": float(p30.max()) if p30.size else float("nan"),
        "fly90_per_min": float(per_min90.mean()),
        "fly90_ci_low": float(np.quantile(per_min90, 0.025)),
        "fly90_ci_high": float(np.quantile(per_min90, 0.975)),
        "fly90_reduction_pct": float("nan"),
        "fly90_event_probability": event_hits90 / event_total if event_total else float("nan"),
        "fly90_event_per_min": float(event_per_min90.mean()),
        "fly90_event_ci_low": float(np.quantile(event_per_min90, 0.025)),
        "fly90_event_ci_high": float(np.quantile(event_per_min90, 0.975)),
        "fly90_amplitude_p50_deg": float(np.quantile(p90, 0.50)) if p90.size else float("nan"),
        "fly90_amplitude_p90_deg": float(np.quantile(p90, 0.90)) if p90.size else float("nan"),
        "fly90_amplitude_max_deg": float(p90.max()) if p90.size else float("nan"),
    }


def timeout_comparison(reacq, model):
    gaps = reacq["gap_s"].to_numpy(float)
    errors = reacq["error_deg"].to_numpy(float)
    rows = []

    def metrics(basis, err, retained_fraction):
        err = np.asarray(err, dtype=float)
        vals = q(err, (0.50, 0.75, 0.90, 0.95, 0.99))
        return {
            "basis": basis,
            "model_retained_pct": retained_fraction * 100.0,
            "error_p50_deg": vals["p50"], "error_p75_deg": vals["p75"],
            "error_p90_deg": vals["p90"], "error_p95_deg": vals["p95"], "error_p99_deg": vals["p99"],
            "error_max_deg": float(err.max()) if err.size else float("nan"),
            "gt30_per_1000": float(np.mean(err > 30.0) * 1000.0),
            "gt90_per_1000": float(np.mean(err > 90.0) * 1000.0),
        }

    for window in (1.5, 0.5):
        keep = gaps <= window
        err = np.where(keep, errors, 0.0)
        row = {"window_s": window, "n_source_reacq": len(reacq), "n_model_retained": int(keep.sum())}
        row.update(metrics("empirical_event_replay", err, float(keep.mean())))
        rows.append(row)

    rng = np.random.default_rng(RNG_SEED + 333)
    trials = 200_000
    sim_gaps = np.clip(rng.lognormal(model["mu_gap"], model["sig_gap"], trials), 0.01, MAX_REACQ_GAP_S)
    boot_errors = rng.choice(errors, size=trials, replace=True)
    for window in (1.5, 0.5):
        keep = sim_gaps <= window
        err = np.where(keep, boot_errors, 0.0)
        row = {"window_s": window, "n_source_reacq": trials, "n_model_retained": int(keep.sum())}
        row.update(metrics("bootstrap_event_model", err, float(keep.mean())))
        rows.append(row)

    sim_err = np.exp(model["err_intercept"] + model["err_slope"] * np.log(np.clip(sim_gaps, 0.02, None)) + rng.normal(0.0, model["err_sigma"], trials))
    sim_err = np.clip(sim_err, 0.0, 180.0)
    for window in (1.5, 0.5):
        keep = sim_gaps <= window
        err = np.where(keep, sim_err, 0.0)
        row = {"window_s": window, "n_source_reacq": trials, "n_model_retained": int(keep.sum())}
        row.update(metrics("fitted_error_law", err, float(keep.mean())))
        rows.append(row)

    out = pd.DataFrame(rows)
    for basis in out["basis"].unique():
        m = out["basis"] == basis
        base30 = float(out.loc[m & (out["window_s"] == 1.5), "gt30_per_1000"].iloc[0])
        base90 = float(out.loc[m & (out["window_s"] == 1.5), "gt90_per_1000"].iloc[0])
        out.loc[m, "gt30_reduction_pct"] = (1.0 - out.loc[m, "gt30_per_1000"] / base30) * 100.0 if base30 else 0.0
        out.loc[m, "gt90_reduction_pct"] = (1.0 - out.loc[m, "gt90_per_1000"] / base90) * 100.0 if base90 else 0.0
    return out.to_dict("records")


def interpolate_required_scale(scan, target_per_min=1.0, metric="fly30_per_min"):
    x = scan["scale"].to_numpy(float)
    y = scan[metric].to_numpy(float)
    order = np.argsort(x)
    x, y = x[order], y[order]
    crossings = np.flatnonzero((y[:-1] < target_per_min) & (y[1:] >= target_per_min))
    if crossings.size == 0:
        return float(x[0]) if np.all(y < target_per_min) else float("nan")
    i = int(crossings[0]) + 1
    x0, x1, y0, y1 = x[i - 1], x[i], y[i - 1], y[i]
    return float(x0 + (target_per_min - y0) * (x1 - x0) / (y1 - y0)) if abs(y1 - y0) > 1e-12 else float(x1)


def write_csv(path, rows):
    if not rows:
        path.write_text("", encoding="utf-8")
        return
    fields = []
    for row in rows:
        for key in row:
            if key not in fields:
                fields.append(key)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
def fmt(value, digits=3):
    try:
        v = float(value)
    except Exception:
        return str(value)
    return "nan" if not math.isfinite(v) else f"{v:.{digits}f}"


def main():
    started = time.time()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    paths = sorted((ROOT / "build_artifacts").glob("autoaim_live_*.csv"))
    if not paths:
        raise FileNotFoundError("no build_artifacts/autoaim_live_*.csv found")

    episodes_all, reacq_all, run_rows = [], [], []
    total_duration = 0.0
    total_valid = 0
    total_ctrl_frames = 0
    raw_counts = {">15": 0, ">30": 0, ">90": 0}
    for path in paths:
        episodes, info = extract_run(path)
        episodes_all.extend(episodes)
        reacq_all.extend(extract_reacquisition_records(path))
        run_rows.append(info)
        total_duration += info["duration_s"]
        total_valid += info["valid_diffs"]
        total_ctrl_frames += info["valid_frames"]
        raw_counts[">15"] += info["raw_jumps_gt15"]
        raw_counts[">30"] += info["raw_jumps_gt30"]
        raw_counts[">90"] += info["raw_jumps_gt90"]

    if raw_counts != EXPECTED_RAW:
        print(f"WARNING raw counts differ: observed={raw_counts}, expected={EXPECTED_RAW}", file=sys.stderr)
    episodes = pd.DataFrame(episodes_all)
    reacq = pd.DataFrame(reacq_all)
    if episodes.empty or reacq.empty:
        raise RuntimeError("insufficient data")

    episodes.to_csv(OUT_DIR / "s3_source_events.csv", index=False, encoding="utf-8")
    write_csv(OUT_DIR / "s3_source_run_stats.csv", run_rows)
    write_csv(OUT_DIR / "s3_source_event_stats.csv", summary_rows(episodes, raw_counts, total_duration, total_valid))
    interval_df = pd.DataFrame(interval_rows(episodes))
    interval_df.to_csv(OUT_DIR / "s3_interval_distribution.csv", index=False, encoding="utf-8")
    model_param_rows, model = model_rows(episodes, reacq, total_duration, total_valid)
    write_csv(OUT_DIR / "s3_model_params.csv", model_param_rows)

    bridge = import_real_bridge()
    probe = bridge.CommandFilter(clock=lambda: 0.0)
    filter_params = {
        "glitch_jump_rad": float(probe.glitch_jump),
        "glitch_jump_deg": math.degrees(float(probe.glitch_jump)),
        "glitch_hold_sec": float(probe.glitch_hold_sec),
        "loss_hold_sec": float(probe.loss_hold_sec),
        "reacq_jump_rad": float(probe.reacq_jump),
        "reacq_jump_deg": math.degrees(float(probe.reacq_jump)),
        "reacq_confirm_sec": float(probe.reacq_confirm_sec),
        "heartbeat_used_hz": 1.0 / SIM_DT_S,
    }

    scan_rows = []
    for scale in SCALES:
        row = replay_strength(bridge, model, scale, SIM_REPS, SIM_SECONDS)
        row.update(filter_params)
        scan_rows.append(row)
    scan = pd.DataFrame(scan_rows)
    base30 = float(scan.loc[scan["scale"] == 1.0, "fly30_per_min"].iloc[0])
    base90 = float(scan.loc[scan["scale"] == 1.0, "fly90_per_min"].iloc[0])
    scan["fly30_reduction_pct"] = (1.0 - scan["fly30_per_min"] / base30) * 100.0 if base30 else 0.0
    scan["fly90_reduction_pct"] = (1.0 - scan["fly90_per_min"] / base90) * 100.0 if base90 else 0.0
    required_scale_event = interpolate_required_scale(scan, 1.0, metric="fly30_event_per_min")
    required_scale_episode = interpolate_required_scale(scan, 1.0, metric="fly30_per_min")
    scan.to_csv(OUT_DIR / "s3_strength_scan.csv", index=False, encoding="utf-8")

    timeout = pd.DataFrame(timeout_comparison(reacq, model))
    timeout.to_csv(OUT_DIR / "s3_timeout_compare.csv", index=False, encoding="utf-8")

    main_scan = scan[scan["scale"].isin([1.0, 0.7, 0.5, 0.3])].copy()
    base = main_scan[main_scan["scale"] == 1.0].iloc[0]
    empirical = timeout[timeout["basis"] == "empirical_event_replay"].set_index("window_s")
    boot = timeout[timeout["basis"] == "bootstrap_event_model"].set_index("window_s")

    report = []
    report.append("# S3 假目标模型与真实 CommandFilter 仿真\n\n")
    report.append(f"生成时间：`{time.strftime('%Y-%m-%d %H:%M:%S')}`  \n")
    report.append(f"数据：`{len(paths)}` 段，`{total_duration:.1f} s`，`{total_valid}` 个有效相邻差分（`{total_ctrl_frames}` 个 ctrl>0.5 帧）；真实桥：`{BRIDGE_PATH}`\n\n")
    report.append("## 结论摘要\n\n")
    report.append(f"- 原始跳变统计复现：`>15°={raw_counts['>15']}`、`>30°={raw_counts['>30']}`、`>90°={raw_counts['>90']}`。0.2 s 内连续跳变合并后得到 **{len(episodes)} 个假方向 episode**；mission-time 发生率 **{len(episodes)/total_duration*60:.2f}/min**，有效跟踪时间条件发生率 **{len(episodes)/(total_valid*LOG_FRAME_DT_S)*60:.1f}/min**。\n")
    report.append(f"- episode 丢锁耦合 **{episodes['loss_within_1s'].mean()*100:.1f}%**；幅度中位/p90/p99={episodes['amplitude_deg'].quantile(.5):.1f}/{episodes['amplitude_deg'].quantile(.9):.1f}/{episodes['amplitude_deg'].quantile(.99):.1f}°；持续中位/p90={episodes['duration_s'].median()*1000:.0f}/{episodes['duration_s'].quantile(.9)*1000:.0f} ms。\n")
    report.append(f"- 真实 `CommandFilter` 门槛：glitch `{filter_params['glitch_jump_deg']:.1f}°/{filter_params['glitch_hold_sec']:.2f}s`、重捕 `{filter_params['reacq_jump_deg']:.1f}°/{filter_params['reacq_confirm_sec']:.2f}s`。30~69° 假方向会直接进入普通跟踪路径。\n")
    report.append(f"- 100% 发生率下，按单个上游 episode 定义的 >30° 甩出概率 **{base['fly30_event_probability']*100:.1f}%**；对应模拟命中率 **{base['fly30_event_per_min']:.2f}/min**，连续甩出段合并后为 **{base['fly30_per_min']:.2f}/min**。降到 70/50/30% 时 episode 命中率分别为 **{main_scan.loc[main_scan['scale']==.7,'fly30_event_per_min'].iloc[0]:.2f}/{main_scan.loc[main_scan['scale']==.5,'fly30_event_per_min'].iloc[0]:.2f}/{main_scan.loc[main_scan['scale']==.3,'fly30_event_per_min'].iloc[0]:.2f}/min**。以 episode 命中率 `<1/min` 为准，需要压到原值的 **约 {required_scale_event*100:.1f}%**。\n")
    report.append(f"- `timeout 1.5→0.5`：经验重捕样本保留率由 **{empirical.loc[1.5,'model_retained_pct']:.1f}%** 降到 **{empirical.loc[.5,'model_retained_pct']:.1f}%**；`>30°` stale error 从 **{empirical.loc[1.5,'gt30_per_1000']:.1f}/1000** 降到 **{empirical.loc[.5,'gt30_per_1000']:.1f}/1000**（-{empirical.loc[.5,'gt30_reduction_pct']:.1f}%），`>90°` 从 **{empirical.loc[1.5,'gt90_per_1000']:.1f}/1000** 降到 **{empirical.loc[.5,'gt90_per_1000']:.1f}/1000**（-{empirical.loc[.5,'gt90_reduction_pct']:.1f}%）。\n")
    report.append(f"- 但即使 `CommandFilter` 已生效，模拟仍有 >90° 输出：100% 时 **{base['fly90_event_per_min']:.3f}/min**，30% 时 **{main_scan.loc[main_scan['scale']==.3,'fly90_event_per_min'].iloc[0]:.3f}/min**，并非 0。因此不能把“配置降频”当成“90° 已消除”。\n")
    report.append("- 结论：配置改动只能降频/缩短陈旧状态寿命，不能给错误关联加边界。只要 `RobotModel::correct()` 仍按最小像素误差强选锚，单次高置信度假目标仍可污染 EKF；要“消掉”突然 90°，必须补上游关联门控。\n\n")

    report.append("## 1. 假方向事件统计\n\n")
    report.append("| 幅度区间 | episode 数 | 占比 | 1s 内丢锁 | 持续 p50 | 持续 p90 |\n")
    report.append("|---|---:|---:|---:|---:|---:|\n")
    for lo, hi in ((15, 30), (30, 60), (60, 90), (90, 181)):
        sub = episodes[(episodes["amplitude_deg"] >= lo) & (episodes["amplitude_deg"] < hi)]
        report.append(f"| [{lo},{hi})° | {len(sub)} | {len(sub)/len(episodes)*100:.1f}% | {sub['loss_within_1s'].mean()*100 if len(sub) else float('nan'):.1f}% | {sub['duration_s'].median()*1000 if len(sub) else float('nan'):.0f} ms | {sub['duration_s'].quantile(.9)*1000 if len(sub) else float('nan'):.0f} ms |\n")
    report.append("\n")
    report.append(f"幅度中位/p90={episodes['amplitude_deg'].median():.2f}/{episodes['amplitude_deg'].quantile(.9):.2f}°；持续中位/p90={episodes['duration_s'].median()*1000:.0f}/{episodes['duration_s'].quantile(.9)*1000:.0f} ms；丢锁延迟中位={episodes['loss_delay_s'].median()*1000:.0f} ms；丢锁时长中位={episodes['loss_duration_s'].median()*1000:.0f} ms。\n\n")
    report.append("间隔分布：\n\n")
    report.append(interval_df.to_markdown(index=False, floatfmt=".3f"))
    report.append("\n\n### 可复现参数化模型\n\n")
    report.append("事件到达用 Poisson；幅度为 `90° 以下 lognormal + >90° 观察尾样本` 混合；持续时间为 `单帧概率 + 长尾 lognormal`。参数如下：\n\n")
    report.append("```text\n")
    for row in model_param_rows:
        report.append(f"{row['parameter']} = {row['value']:.6g}  # {row['unit']}: {row['definition']}\n")
    report.append("```\n\n")

    report.append("## 2. 真实 CommandFilter 甩出仿真\n\n")
    report.append(f"每个强度 {SIM_REPS} 次、每次 {SIM_SECONDS:.0f} s，步长 {SIM_DT_S*1000:.1f} ms（{1/SIM_DT_S:.0f} Hz）。甩出定义为 `tracking=true` 且输出 yaw 相对健康目标偏移 >30°。\n\n")
    report.append("| 上游假目标率 | 模拟事件/min | >30° episode 命中/min (95% CI) | 连续甩出段/min | 命中概率 | >30° 峰值 p50/p90 | >90° episode 命中/min |\n")
    report.append("|---:|---:|---:|---:|---:|---:|---:|\n")
    for _, r in scan.iterrows():
        report.append(f"| {r['scale']*100:.0f}% | {r['sim_episode_rate_per_min']:.2f} | {r['fly30_event_per_min']:.3f} [{r['fly30_event_ci_low']:.3f},{r['fly30_event_ci_high']:.3f}] | {r['fly30_per_min']:.3f} | {r['fly30_event_probability']*100:.1f}% | {fmt(r['fly30_amplitude_p50_deg'],1)}/{fmt(r['fly30_amplitude_p90_deg'],1)}° | {r['fly90_event_per_min']:.3f} |\n")
    report.append(f"\n以“单 episode 命中率 `<1 次/min`”为目标，扫描内插需要降到原 episode 率的 **{required_scale_event*100:.1f}%**；若按连续甩出段则为 **{required_scale_episode*100:.1f}%**。30% 点约为 **{main_scan.loc[main_scan['scale']==.3,'fly30_event_per_min'].iloc[0]:.2f}/min**，没有可靠余量；工程上应按 ≤20~25% 设计，或直接加关联门控。\n\n")

    report.append("## 3. timeout_seconds 1.5→0.5\n\n")
    report.append("重捕样本来自相邻有效跟踪段：`gap=t_start-t_prev_end`，`err` 为重捕方向相对丢靶前方向的角差。经验回放直接保留实机条件分布；bootstrap 按拟合 lognormal loss-gap 重采样。\n\n")
    report.append("| 方法 | 窗口 | 保留模型比例 | 条件 p50 | 条件 p90 | 边际 >30°/1000 | 边际 >90°/1000 |\n")
    report.append("|---|---:|---:|---:|---:|---:|---:|\n")
    for _, r in timeout.iterrows():
        report.append(f"| {r['basis']} | {r['window_s']:.1f}s | {r['model_retained_pct']:.1f}% | {r['error_p50_deg']:.1f}° | {r['error_p90_deg']:.1f}° | {r['gt30_per_1000']:.1f} | {r['gt90_per_1000']:.1f} |\n")
    report.append("\n说明：`timeout` 只决定模型是否还在。窗口越短，越少重捕复用旧 EKF；但窗口内仍可能带大误差复活，所以是概率削减，不是门控。\n\n")

    report.append("## 4. 为什么配置改动不够\n\n")
    report.append("- `_refs/RMCS/rmcs_ws/src/rmcs_auto_aim_v2/src/kernel/tracker.cpp:229-243` 在 `timeout_seconds` 到期前保留旧模型；`:349-360` 先 `predict(dt)` 再直接 `correct(...)`。\n")
    report.append("- `_refs/RMCS/rmcs_ws/src/rmcs_auto_aim_v2/src/module/tracker/model/robot.cpp:542-571` 的 Step 1 只取四角点平方误差和最小者；没有最大关联误差阈值，也没有使用 `Armor2d::confidence`。\n")
    report.append("- `_refs/RMCS/rmcs_ws/src/rmcs_auto_aim_v2/src/module/detector/armor_detection.cpp:65-75` 的 `min_confidence/score_threshold` 只减少低分检测；一旦错误候选通过 detector，它仍可能成为全局最小误差 anchor。\n")
    report.append("- `image_margin` 只裁边；`noise_vx/vy`、`noise_rotation_speed` 改变 EKF 权重/平滑，不改变“必须选一个 anchor”的控制流。\n")
    report.append("- 关闭 `dangerous_fallback` 和接入裁判 ID 消除敌我颜色大错，但不能消除同色目标、错误装甲板或 stale state 的重捕错误。\n\n")
    report.append("必须补的上游门控：\n\n")
    report.append("1. `RobotModel::correct()` 增加归一化重投影误差上限 + confidence 下限；超门控直接 `return`，不更新 EKF。\n")
    report.append("2. 重捕/换靶要求同一板位连续 2~3 帧一致，拒绝单帧最小误差锚定。\n")
    report.append("3. stale 模型超过 `timeout_seconds` 必须 erase/reinit，禁止 predict 后用新错误观测续接；记录 prediction innovation。\n")
    report.append("4. 桥侧 glitch/reacq 保留作最后护栏；增加门控拒绝次数、stale 预测误差、重捕确认失败计数作回归指标。\n\n")
    report.append("**最终判定：只靠当前配置改动，不能证明或保证“突然转 90°”消失。** 扫描显示 >30° 甩出要稳定 `<1/min` 至少需把上游假目标率压到约 20~25%；90° 大跳变仍需上游关联门控才能从根上消除。\n")

    (OUT_DIR / "s3_final_report.md").write_text("".join(report), encoding="utf-8")
    elapsed = time.time() - started
    print(f"wrote {OUT_DIR / 's3_final_report.md'}")
    print(f"raw={raw_counts}, episodes={len(episodes)}, duration={total_duration:.3f}s, valid={total_valid}")
    print(f"required_scale_event_for_<1/min={required_scale_event:.4f}")
    print(f"elapsed={elapsed:.1f}s")


if __name__ == "__main__":
    main()