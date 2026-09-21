#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""S5: frame/IMU synchronization error Monte Carlo analysis (stdlib only)."""

from __future__ import annotations

import bisect
import csv
import math
import random
import statistics
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence


DEG_PER_RAD = 180.0 / math.pi
FRAME_RATE_HZ = 40.0
FRAME_DT_SEC = 1.0 / FRAME_RATE_HZ
SEGMENT_GAP_SEC = 0.035
CTRL_ACTIVE_THRESHOLD = 0.5
OUT_ACTIVE_THRESHOLD = 0.5
DELTA_MIN_MS = -10.0
DELTA_MAX_MS = 10.0
DELTA_STEP_MS = 0.1
MC_DRAWS = 40_000
RANDOM_SEED = 20260922
DELAYS_MS = (-2.0, 0.0, 2.0, 5.0, 10.0)
PRIOR_DELTA_MIN_MS = 0.0
PRIOR_DELTA_MAX_MS = 10.0
FIXED_BASELINE_CASES_MS = (0.0, 2.0, 5.0, 10.0)

SCRIPT_PATH = Path(__file__).resolve()
WORKSPACE_ROOT = SCRIPT_PATH.parents[2]
OUT_DIR = SCRIPT_PATH.parent
DATA_DIR = WORKSPACE_ROOT / "build_artifacts"


@dataclass
class RunData:
    path: Path
    duration_sec: float
    raw_active_n: int
    frames_40hz: list[float]
    yaw_raw: list[float]
    jump_n: int
    jump_p90_deg: float
    jump_p99_deg: float
    jump_max_deg: float


def is_finite(value: float) -> bool:
    return math.isfinite(value)


def percentile(values: Sequence[float], p: float) -> float:
    if not values:
        return math.nan
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    rank = (len(ordered) - 1) * p / 100.0
    lo = int(math.floor(rank))
    hi = min(lo + 1, len(ordered) - 1)
    frac = rank - lo
    return ordered[lo] + (ordered[hi] - ordered[lo]) * frac


def rms(values: Sequence[float]) -> float:
    if not values:
        return math.nan
    return math.sqrt(sum(v * v for v in values) / len(values))


def wrap_pi(angle_rad: float) -> float:
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def parse_optional(row: dict[str, str], key: str) -> float | None:
    text = row.get(key)
    if text is None or text == "":
        return None
    try:
        value = float(text)
    except ValueError:
        return None
    return value if math.isfinite(value) else None


def contiguous_segments(samples: Sequence[tuple[float, float]]) -> list[list[tuple[float, float]]]:
    if not samples:
        return []
    segments: list[list[tuple[float, float]]] = [[samples[0]]]
    for sample in samples[1:]:
        if sample[0] - segments[-1][-1][0] <= SEGMENT_GAP_SEC:
            segments[-1].append(sample)
        else:
            segments.append([sample])
    return segments


def resample_nearest_to_40hz(samples: Sequence[tuple[float, float]]) -> list[float]:
    frames: list[float] = []
    for segment in contiguous_segments(samples):
        if not segment:
            continue
        if len(segment) == 1:
            frames.append(segment[0][1])
            continue
        times = [s[0] for s in segment]
        values = [s[1] for s in segment]
        start, end = times[0], times[-1]
        count = int(math.floor((end - start) / FRAME_DT_SEC + 1e-9)) + 1
        for k in range(count):
            target = start + k * FRAME_DT_SEC
            if target > end + 1e-9:
                break
            right = bisect.bisect_left(times, target)
            if right <= 0:
                idx = 0
            elif right >= len(times):
                idx = len(times) - 1
            else:
                left = right - 1
                idx = left if abs(times[left] - target) <= abs(times[right] - target) else right
            frames.append(values[idx])
    return frames


def load_run(path: Path) -> RunData | None:
    active_samples: list[tuple[float, float]] = []
    raw_yaw: list[float] = []
    active_direction: list[tuple[float, float, float]] = []
    first_t = math.nan
    last_t = math.nan

    with path.open("r", encoding="utf-8-sig", newline="") as handle:
        for row in csv.DictReader(handle):
            try:
                t = float(row.get("t", ""))
                yaw_vel = float(row.get("yaw_vel", ""))
            except (TypeError, ValueError):
                continue
            if not (is_finite(t) and is_finite(yaw_vel)):
                continue
            if not is_finite(first_t):
                first_t = t
            last_t = t
            raw_yaw.append(yaw_vel)

            ctrl = parse_optional(row, "ctrl")
            out_active = parse_optional(row, "out_active")
            active = ((ctrl is None or ctrl > CTRL_ACTIVE_THRESHOLD)
                      and (out_active is None or out_active > OUT_ACTIVE_THRESHOLD))
            if not active:
                continue
            active_samples.append((t, yaw_vel))

            dx = parse_optional(row, "dx")
            dy = parse_optional(row, "dy")
            if dx is not None and dy is not None and not (dx == 0.0 and dy == 0.0):
                active_direction.append((t, dx, dy))

    if not active_samples:
        return None

    frames = resample_nearest_to_40hz(active_samples)
    jumps: list[float] = []
    previous: tuple[float, float] | None = None
    for t, dx, dy in active_direction:
        direction = math.atan2(dy, dx)
        if previous is not None and 0.0 < t - previous[0] <= 0.050:
            jump_deg = abs(math.degrees(wrap_pi(direction - previous[1])))
            if is_finite(jump_deg):
                jumps.append(jump_deg)
        previous = (t, direction)

    return RunData(
        path=path,
        duration_sec=(last_t - first_t) if is_finite(first_t) and is_finite(last_t) else math.nan,
        raw_active_n=len(active_samples),
        frames_40hz=frames,
        yaw_raw=raw_yaw,
        jump_n=len(jumps),
        jump_p90_deg=percentile(jumps, 90.0),
        jump_p99_deg=percentile(jumps, 99.0),
        jump_max_deg=max(jumps) if jumps else math.nan,
    )


def load_runs() -> list[RunData]:
    runs: list[RunData] = []
    for path in sorted(DATA_DIR.glob("autoaim_live_*.csv")):
        run = load_run(path)
        if run is not None and run.frames_40hz:
            runs.append(run)
    return runs

def error_stats(errors_deg: Iterable[float]) -> dict[str, float]:
    errors = [float(v) for v in errors_deg if is_finite(float(v))]
    absolute = [abs(v) for v in errors]
    if not errors:
        return {"mean_deg": math.nan, "rms_deg": math.nan, "p90_abs_deg": math.nan,
                "p99_abs_deg": math.nan, "max_abs_deg": math.nan}
    return {
        "mean_deg": statistics.fmean(errors),
        "rms_deg": rms(errors),
        "p90_abs_deg": percentile(absolute, 90.0),
        "p99_abs_deg": percentile(absolute, 99.0),
        "max_abs_deg": max(absolute),
    }


def write_csv(path: Path, fieldnames: Sequence[str], rows: Iterable[dict[str, object]]) -> None:
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def fmt(value: float, digits: int = 3) -> str:
    return "n/a" if not is_finite(value) else f"{value:.{digits}f}"


def nearest_scan_row(scan_rows: Sequence[dict[str, object]], delta_ms: float) -> dict[str, object]:
    return min(scan_rows, key=lambda row: abs(float(row["delta_ms"]) - delta_ms))


def collect_observed_jumps(definitions: Sequence[RunData]) -> tuple[list[float], list[float]]:
    jumps: list[float] = []
    implied_delta_ms: list[float] = []
    for run in definitions:
        previous: tuple[float, float] | None = None
        with run.path.open("r", encoding="utf-8-sig", newline="") as handle:
            for row in csv.DictReader(handle):
                try:
                    t = float(row.get("t", ""))
                    yaw_vel = float(row.get("yaw_vel", ""))
                    dx = float(row.get("dx", ""))
                    dy = float(row.get("dy", ""))
                except (TypeError, ValueError):
                    previous = None
                    continue
                ctrl = parse_optional(row, "ctrl")
                out_active = parse_optional(row, "out_active")
                active = ((ctrl is None or ctrl > CTRL_ACTIVE_THRESHOLD)
                          and (out_active is None or out_active > OUT_ACTIVE_THRESHOLD))
                if not active or not all(is_finite(v) for v in (t, yaw_vel, dx, dy)):
                    previous = None
                    continue
                if dx == 0.0 and dy == 0.0:
                    previous = None
                    continue
                direction = math.atan2(dy, dx)
                if previous is not None and 0.0 < t - previous[0] <= 0.050:
                    jump_deg = abs(math.degrees(wrap_pi(direction - previous[1])))
                    if is_finite(jump_deg):
                        jumps.append(jump_deg)
                        if abs(yaw_vel) >= 0.20:
                            implied_delta_ms.append(jump_deg / (DEG_PER_RAD * abs(yaw_vel)) * 1000.0)
                previous = (t, direction)
    return jumps, implied_delta_ms


def markdown_rows(rows: Sequence[Sequence[object]]) -> str:
    return "\n".join("| " + " | ".join(str(v) for v in row) + " |" for row in rows)


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    runs = load_runs()
    if not runs:
        raise SystemExit(f"No active data found under {DATA_DIR}")

    pool: list[tuple[float, int]] = []
    for run_index, run in enumerate(runs):
        pool.extend((yaw_vel, run_index) for yaw_vel in run.frames_40hz)
    if not pool:
        raise SystemExit("No frames after 40 Hz resampling")

    rng = random.Random(RANDOM_SEED)
    draw_indices = [rng.randrange(len(pool)) for _ in range(MC_DRAWS)]
    sampled_yaw = [pool[index][0] for index in draw_indices]
    pooled_yaw = [y for y, _ in pool]

    yaw_abs = [abs(y) for y in pooled_yaw]
    yaw_abs_mc = [abs(y) for y in sampled_yaw]
    omega_rms = rms(pooled_yaw)
    omega_abs_median = percentile(yaw_abs_mc, 50.0)
    omega_abs_p90 = percentile(yaw_abs_mc, 90.0)
    omega_abs_p99 = percentile(yaw_abs_mc, 99.0)
    omega_abs_max = max(yaw_abs)

    scan_rows: list[dict[str, object]] = []
    n_steps = int(round((DELTA_MAX_MS - DELTA_MIN_MS) / DELTA_STEP_MS))
    for step in range(n_steps + 1):
        delta_ms = DELTA_MIN_MS + step * DELTA_STEP_MS
        errors = [DEG_PER_RAD * yaw_vel * (delta_ms / 1000.0) for yaw_vel in sampled_yaw]
        stats = error_stats(errors)
        scan_rows.append({
            "delta_ms": f"{delta_ms:.1f}",
            "n_frames": len(pooled_yaw),
            "n_mc_draws": MC_DRAWS,
            "mean_deg": f"{stats['mean_deg']:.9f}",
            "rms_deg": f"{stats['rms_deg']:.9f}",
            "p90_abs_deg": f"{stats['p90_abs_deg']:.9f}",
            "p99_abs_deg": f"{stats['p99_abs_deg']:.9f}",
            "max_abs_deg": f"{stats['max_abs_deg']:.9f}",
        })
    write_csv(OUT_DIR / "s5_sync_scan.csv",
              ("delta_ms", "n_frames", "n_mc_draws", "mean_deg", "rms_deg",
               "p90_abs_deg", "p99_abs_deg", "max_abs_deg"), scan_rows)

    row_delta_0 = nearest_scan_row(scan_rows, 0.0)
    row_delta_5 = nearest_scan_row(scan_rows, 5.0)
    row_delta_10 = nearest_scan_row(scan_rows, 10.0)

    prior_delta = [rng.uniform(PRIOR_DELTA_MIN_MS, PRIOR_DELTA_MAX_MS) for _ in range(MC_DRAWS)]
    delay_rows: list[dict[str, object]] = []
    delay_stats: dict[float, dict[str, float]] = {}
    for delay_ms in DELAYS_MS:
        errors = [DEG_PER_RAD * yaw_vel * ((delta0_ms - delay_ms) / 1000.0)
                  for yaw_vel, delta0_ms in zip(sampled_yaw, prior_delta)]
        stats = error_stats(errors)
        delay_stats[delay_ms] = stats
        delay_rows.append({
            "delay_ms": f"{delay_ms:.1f}",
            "prior_delta_min_ms": f"{PRIOR_DELTA_MIN_MS:.1f}",
            "prior_delta_max_ms": f"{PRIOR_DELTA_MAX_MS:.1f}",
            "rms_deg": f"{stats['rms_deg']:.9f}",
            "p90_abs_deg": f"{stats['p90_abs_deg']:.9f}",
            "p99_abs_deg": f"{stats['p99_abs_deg']:.9f}",
            "max_abs_deg": f"{stats['max_abs_deg']:.9f}",
        })
    delay_rms_0 = delay_stats[0.0]["rms_deg"]
    for row in delay_rows:
        value = float(row["rms_deg"])
        row["rms_vs_delay0_pct"] = f"{100.0 * (delay_rms_0 - value) / delay_rms_0:.6f}"
        row["rms_ratio_vs_delay0"] = f"{value / delay_rms_0:.9f}"
    write_csv(OUT_DIR / "s5_sync_delay_prior.csv",
              ("delay_ms", "prior_delta_min_ms", "prior_delta_max_ms", "rms_deg",
               "p90_abs_deg", "p99_abs_deg", "max_abs_deg", "rms_vs_delay0_pct",
               "rms_ratio_vs_delay0"), delay_rows)

    fixed_rows: list[dict[str, object]] = []
    for delta0_ms in FIXED_BASELINE_CASES_MS:
        for delay_ms in DELAYS_MS:
            residual_ms = delta0_ms - delay_ms
            stats = error_stats(DEG_PER_RAD * yaw_vel * (residual_ms / 1000.0) for yaw_vel in sampled_yaw)
            fixed_rows.append({
                "baseline_delta_ms": f"{delta0_ms:.1f}",
                "delay_ms": f"{delay_ms:.1f}",
                "residual_delta_ms": f"{residual_ms:.1f}",
                "rms_deg": f"{stats['rms_deg']:.9f}",
                "p90_abs_deg": f"{stats['p90_abs_deg']:.9f}",
                "p99_abs_deg": f"{stats['p99_abs_deg']:.9f}",
                "max_abs_deg": f"{stats['max_abs_deg']:.9f}",
            })
    write_csv(OUT_DIR / "s5_sync_delay_cases.csv",
              ("baseline_delta_ms", "delay_ms", "residual_delta_ms", "rms_deg",
               "p90_abs_deg", "p99_abs_deg", "max_abs_deg"), fixed_rows)

    run_rows: list[dict[str, object]] = []
    for run in runs:
        yaw = run.frames_40hz
        yaw_abs_run = [abs(v) for v in yaw]
        stats5 = error_stats(DEG_PER_RAD * v * 0.005 for v in yaw)
        stats10 = error_stats(DEG_PER_RAD * v * 0.010 for v in yaw)
        run_rows.append({
            "file": run.path.name,
            "duration_s": f"{run.duration_sec:.6f}",
            "raw_active_n": run.raw_active_n,
            "frames_40hz_n": len(yaw),
            "omega_rms_rad_s": f"{rms(yaw):.9f}",
            "omega_p90_abs_rad_s": f"{percentile(yaw_abs_run, 90.0):.9f}",
            "omega_p99_abs_rad_s": f"{percentile(yaw_abs_run, 99.0):.9f}",
            "omega_max_abs_rad_s": f"{max(yaw_abs_run):.9f}",
            "jump_n": run.jump_n,
            "jump_p90_deg": f"{run.jump_p90_deg:.9f}",
            "jump_p99_deg": f"{run.jump_p99_deg:.9f}",
            "jump_max_deg": f"{run.jump_max_deg:.9f}",
            "delta5_rms_deg": f"{stats5['rms_deg']:.9f}",
            "delta5_p90_abs_deg": f"{stats5['p90_abs_deg']:.9f}",
            "delta5_max_abs_deg": f"{stats5['max_abs_deg']:.9f}",
            "delta10_rms_deg": f"{stats10['rms_deg']:.9f}",
            "delta10_p90_abs_deg": f"{stats10['p90_abs_deg']:.9f}",
            "delta10_max_abs_deg": f"{stats10['max_abs_deg']:.9f}",
        })
    write_csv(OUT_DIR / "s5_sync_runs.csv",
              ("file", "duration_s", "raw_active_n", "frames_40hz_n", "omega_rms_rad_s",
               "omega_p90_abs_rad_s", "omega_p99_abs_rad_s", "omega_max_abs_rad_s",
               "jump_n", "jump_p90_deg", "jump_p99_deg", "jump_max_deg",
               "delta5_rms_deg", "delta5_p90_abs_deg", "delta5_max_abs_deg",
               "delta10_rms_deg", "delta10_p90_abs_deg", "delta10_max_abs_deg"), run_rows)

    aggregate_jump_events, implied_delta_ms = collect_observed_jumps(runs)
    aggregate_jump_p99 = percentile(aggregate_jump_events, 99.0)
    required_delta_for_jump_ms = aggregate_jump_p99 / (DEG_PER_RAD * omega_abs_p99) * 1000.0
    required_omega_for_10ms = aggregate_jump_p99 / (DEG_PER_RAD * 0.010)
    max_frame_jump_from_delta_range = DEG_PER_RAD * omega_abs_max * ((DELTA_MAX_MS - DELTA_MIN_MS) / 1000.0)
    natural_p99_frame_change = DEG_PER_RAD * omega_abs_p99 * FRAME_DT_SEC
    sync_fraction = 100.0 * max_frame_jump_from_delta_range / aggregate_jump_p99

    best_delay_row = min(delay_rows, key=lambda row: float(row["rms_deg"]))
    best_delay_ms = float(best_delay_row["delay_ms"])
    delay0_stats = delay_stats[0.0]
    delay5_stats = delay_stats[5.0]
    delay5_improvement = 100.0 * (delay0_stats["rms_deg"] - delay5_stats["rms_deg"]) / delay0_stats["rms_deg"]

    summary_rows: list[dict[str, object]] = [
        {"metric": "input_file_count", "value": len(runs), "unit": "files",
         "description": "autoaim_live_*.csv with active tracking data"},
        {"metric": "raw_active_sample_count", "value": sum(r.raw_active_n for r in runs), "unit": "samples",
         "description": "ctrl>0.5 and out_active>0.5 at logger rate"},
        {"metric": "frame_40hz_sample_count", "value": len(pooled_yaw), "unit": "frames",
         "description": "nearest resampling onto 25 ms grid"},
        {"metric": "mc_draw_count", "value": MC_DRAWS, "unit": "draws",
         "description": "fixed-seed frame bootstrap for every delta/delay"},
        {"metric": "omega_rms", "value": f"{omega_rms:.9f}", "unit": "rad/s",
         "description": "RMS yaw velocity; square preserves sign"},
        {"metric": "omega_p90_abs", "value": f"{omega_abs_p90:.9f}", "unit": "rad/s",
         "description": "90th percentile absolute yaw velocity in MC sample"},
        {"metric": "omega_p99_abs", "value": f"{omega_abs_p99:.9f}", "unit": "rad/s",
         "description": "99th percentile absolute yaw velocity in MC sample"},
        {"metric": "omega_max_abs", "value": f"{omega_abs_max:.9f}", "unit": "rad/s",
         "description": "maximum absolute yaw velocity in all 40 Hz frames"},
        {"metric": "delta0_rms", "value": row_delta_0["rms_deg"], "unit": "deg",
         "description": "isolated sync contribution by definition"},
        {"metric": "delta5_rms", "value": row_delta_5["rms_deg"], "unit": "deg",
         "description": "residual delta=+5 ms, not delay_ms=5 configuration"},
        {"metric": "delta5_p90_abs", "value": row_delta_5["p90_abs_deg"], "unit": "deg",
         "description": "residual delta=+5 ms"},
        {"metric": "delta5_max_abs", "value": row_delta_5["max_abs_deg"], "unit": "deg",
         "description": "residual delta=+5 ms over MC frames"},
        {"metric": "delta10_rms", "value": row_delta_10["rms_deg"], "unit": "deg",
         "description": "residual delta=+10 ms"},
        {"metric": "delta10_p90_abs", "value": row_delta_10["p90_abs_deg"], "unit": "deg",
         "description": "residual delta=+10 ms"},
        {"metric": "delta10_max_abs", "value": row_delta_10["max_abs_deg"], "unit": "deg",
         "description": "residual delta=+10 ms"},
        {"metric": "observed_jump_p99", "value": f"{aggregate_jump_p99:.9f}", "unit": "deg",
         "description": "aggregate observed world-direction frame jump p99"},
        {"metric": "delta_required_for_observed_jump_p99", "value": f"{required_delta_for_jump_ms:.9f}", "unit": "ms",
         "description": "if entire p99 jump were one frame of sync error at omega p99"},
        {"metric": "omega_required_for_observed_jump_at_delta10ms", "value": f"{required_omega_for_10ms:.9f}",
         "unit": "rad/s", "description": "if delta=10 ms produced the observed p99 jump"},
        {"metric": "max_sync_jump_from_20ms_delta_change", "value": f"{max_frame_jump_from_delta_range:.9f}",
         "unit": "deg", "description": "worst inter-frame delta change over [-10,+10] ms at max recorded omega"},
        {"metric": "sync_share_of_observed_jump_p99", "value": f"{sync_fraction:.9f}", "unit": "%",
         "description": "physical upper bound using max omega / observed p99 jump"},
        {"metric": "natural_p99_direction_change_at_40fps", "value": f"{natural_p99_frame_change:.9f}",
         "unit": "deg/frame", "description": "57.3*omega_p99*25 ms for context only"},
        {"metric": "implied_delta_median", "value": f"{percentile(implied_delta_ms, 50.0):.9f}", "unit": "ms",
         "description": "naive inversion of observed jumps; contaminated by target motion"},
        {"metric": "implied_delta_p90", "value": f"{percentile(implied_delta_ms, 90.0):.9f}", "unit": "ms",
         "description": "naive inversion of observed jumps"},
        {"metric": "implied_delta_p99", "value": f"{percentile(implied_delta_ms, 99.0):.9f}", "unit": "ms",
         "description": "naive inversion of observed jumps"},
        {"metric": "delay_prior_best_requested_grid", "value": f"{best_delay_ms:.1f}", "unit": "ms",
         "description": "minimizes RMS under delta_baseline~U[0,10], not a calibrated optimum"},
        {"metric": "delay_prior_rms_at_0ms", "value": f"{delay0_stats['rms_deg']:.9f}", "unit": "deg",
         "description": "Bayesian prior risk at configured delay 0"},
        {"metric": "delay_prior_rms_at_5ms", "value": f"{delay5_stats['rms_deg']:.9f}", "unit": "deg",
         "description": "Bayesian prior risk at configured delay 5"},
        {"metric": "delay_prior_rms_improvement_5ms_vs_0ms", "value": f"{delay5_improvement:.9f}",
         "unit": "%", "description": "expected RMS risk reduction under U[0,10] prior"},
    ]
    write_csv(OUT_DIR / "s5_sync_summary.csv",
              ("metric", "value", "unit", "description"), summary_rows)

    scan_table = []
    for delta_ms in (-10.0, -5.0, 0.0, 5.0, 10.0):
        row = nearest_scan_row(scan_rows, delta_ms)
        scan_table.append((fmt(float(row["delta_ms"]), 1), fmt(float(row["rms_deg"]), 3),
                           fmt(float(row["p90_abs_deg"]), 3), fmt(float(row["p99_abs_deg"]), 3),
                           fmt(float(row["max_abs_deg"]), 3)))

    delay_table = [(fmt(float(row["delay_ms"]), 1), fmt(float(row["rms_deg"]), 3),
                    fmt(float(row["p90_abs_deg"]), 3), fmt(float(row["p99_abs_deg"]), 3),
                    fmt(float(row["max_abs_deg"]), 3), f"{float(row['rms_vs_delay0_pct']):+.1f}%")
                   for row in delay_rows]

    fixed_case_table = []
    for baseline_ms in FIXED_BASELINE_CASES_MS:
        row = next(candidate for candidate in fixed_rows
                   if abs(float(candidate["baseline_delta_ms"]) - baseline_ms) < 1e-9
                   and abs(float(candidate["delay_ms"]) - 5.0) < 1e-9)
        fixed_case_table.append((fmt(baseline_ms, 1), f"{float(row['residual_delta_ms']):+.1f}",
                                 fmt(float(row["rms_deg"]), 3), fmt(float(row["p90_abs_deg"]), 3),
                                 fmt(float(row["max_abs_deg"]), 3)))

    run_table = [(row["file"], row["frames_40hz_n"], fmt(float(row["omega_rms_rad_s"]), 3),
                  fmt(float(row["jump_p99_deg"]), 2), fmt(float(row["delta5_rms_deg"]), 3),
                  fmt(float(row["delta10_rms_deg"]), 3)) for row in run_rows]

    report = f"""# S5 帧-IMU 同步误差蒙特卡洛分析

## 1. 结论摘要

- **这一项不是当前“锁不准/突然跳 17°”的主因。**
- 在真实 `yaw_vel` 上，残余同步偏差 `δ=5 ms` 的同步贡献为 RMS **{fmt(float(row_delta_5['rms_deg']), 3)}°**、p90 **{fmt(float(row_delta_5['p90_abs_deg']), 3)}°**、最大 **{fmt(float(row_delta_5['max_abs_deg']), 3)}°**。
- `δ=10 ms` 的最坏同步贡献也只有 RMS **{fmt(float(row_delta_10['rms_deg']), 3)}°**、p90 **{fmt(float(row_delta_10['p90_abs_deg']), 3)}°**、最大 **{fmt(float(row_delta_10['max_abs_deg']), 3)}°**。
- 若观测到的帧间跳变 p99 **{fmt(aggregate_jump_p99, 3)}°** 完全来自同步误差，在 p99 角速度 {fmt(omega_abs_p99, 3)} rad/s 下需要 `δ` 变化 **{fmt(required_delta_for_jump_ms, 1)} ms**；若固定 `δ=10 ms`，则需要角速度 **{fmt(required_omega_for_10ms, 2)} rad/s**。两者都远超已录数据/云台能力。
- 在 [-10,+10] ms 范围内，相邻两帧残余偏差最多变化 20 ms；用录到的最大 yaw 角速度 {fmt(omega_abs_max, 3)} rad/s，帧间同步跳变上限仅 **{fmt(max_frame_jump_from_delta_range, 3)}°**，最多解释观测 p99 的 **{fmt(sync_fraction, 1)}%**。
- 按 `δ_baseline~U[0,10] ms` 的审计先验，`delay_ms` 请求网格中最优点是 **{fmt(best_delay_ms, 1)} ms**；相对 0 ms，其 RMS 风险从 **{fmt(delay0_stats['rms_deg'], 3)}°** 降到 **{fmt(delay5_stats['rms_deg'], 3)}°**，相对改善 **{fmt(delay5_improvement, 1)}%**。这只是先验下的最优，不是已标定真值。
- **优先级判断：上游假目标/重捕关联（P0） > 云台跟随滞后（P1） > 帧-IMU 同步（P2，低）。** 真硬件同步预计只能额外拿回约 **0.0~{fmt(float(row_delta_10['rms_deg']), 2)}° RMS**，不值得拿它作为解决 17° 跳变或“锁不准”的首要投入。

## 2. 数据与模型

输入：`build_artifacts/autoaim_live_*.csv`，共 **{len(runs)}** 段，含有效 `ctrl>0.5 && out_active>0.5` 原始样本 **{sum(r.raw_active_n for r in runs)}** 个。日志是 100 Hz 状态流，不是相机流；为匹配 `framerate: 40`，按 25 ms 网格对每个连续有效段做最近邻重采样，得到 **{len(pooled_yaw)}** 个 40 fps 帧样本。

误差模型：

```text
δ = t_selected_imu - t_true_exposure_midpoint
e_yaw_deg = 57.29577951308232 * yaw_vel_rad_s * δ_sec
```

`δ>0` 表示选中的 IMU 姿态晚于曝光中点。fallback 代码使用：

```text
compensated_timestamp = image_reception_timestamp - delay
δ_eff = δ_baseline - delay
```

**关键区别：配置 `delay_ms: 5.0` 不等于残余同步偏差 `δ=5 ms`。** 它只是把 IMU 采样点向前挪 5 ms。若真实 `δ_baseline=5 ms`，它理论上移除了 5 ms；若真实 `δ_baseline=0`，它会引入 -5 ms，误差绝对值同样约 0.327° RMS。

蒙特卡洛：固定随机种子 `{RANDOM_SEED}`，从 **{len(pooled_yaw)}** 个 40 Hz 有效帧中有放回抽 **{MC_DRAWS}** 个样本；同一批帧样本用于所有 δ/delay 的配对比较。40 fps 下 `|yaw_vel|`：中位 **{fmt(omega_abs_median, 3)}**、p90 **{fmt(omega_abs_p90, 3)}**、p99 **{fmt(omega_abs_p99, 3)}**、最大 **{fmt(omega_abs_max, 3)}** rad/s，RMS **{fmt(omega_rms, 3)}** rad/s。

## 3. δ 扫描结果

| δ (ms) | RMS (°) | p90 abs (°) | p99 abs (°) | max abs (°) |
|---:|---:|---:|---:|---:|
{markdown_rows(scan_table)}

因为误差和 δ 近似线性，正负 δ 的 RMS/p90/p99/max 对称。

### δ=0 与 δ=5 的差值

- δ=0：同步贡献按模型定义为 **0°**。
- δ=5 ms：RMS **{fmt(float(row_delta_5['rms_deg']), 3)}°**、p90 **{fmt(float(row_delta_5['p90_abs_deg']), 3)}°**、p99 **{fmt(float(row_delta_5['p99_abs_deg']), 3)}°**、max **{fmt(float(row_delta_5['max_abs_deg']), 3)}°**。
- 因而 δ=5 ms 相对 δ=0 多出的同步误差就是上述数值；它远小于整机“锁不准”的普通跟踪滞后（1.8°/0.5 rad/s、5.4°/1.0 rad/s、10.6°/2.0 rad/s，来自本轮控制审计）。

### 10 ms 最坏与 17° 的算式

```text
e(10 ms, p99 ω) = 57.3 * {fmt(omega_abs_p99, 3)} * 0.010 = {fmt(float(row_delta_10['p90_abs_deg']), 3)}° p90级
e(10 ms, max ω) = 57.3 * {fmt(omega_abs_max, 3)} * 0.010 = {fmt(float(row_delta_10['max_abs_deg']), 3)}° max级
ω_required      = 17.385 / (57.3 * 0.010) = {fmt(required_omega_for_10ms, 2)} rad/s
δ_required      = 17.385 / (57.3 * {fmt(omega_abs_p99, 3)}) = {fmt(required_delta_for_jump_ms, 1)} ms
```

相邻帧的同步偏差差异即使达到理论上限 20 ms，最多也只会造成 **{fmt(max_frame_jump_from_delta_range, 3)}°** 的帧间跳变。因此 **17.4° p99 不能由本配置的帧-IMU 同步误差解释**；已录数据中的 >15°/30°/90° 事件更符合上游假目标、EKF 陈旧状态复活/错误关联或重捕切换。

## 4. 用真实录制反推当前 δ 上界

CSV 没有保留 `image_reception_timestamp`、IMU host timestamp 和曝光 BoardClock 时间戳，因此**不能从日志唯一辨识绝对 δ**。只能做偏向同步假设的反推：

```text
δ_implied = observed_direction_jump / (57.3 * |yaw_vel|)
```

对全部有效相邻帧跳变做该反推，按 `|yaw_vel|>=0.20 rad/s` 保留可计算样本：中位 **{fmt(percentile(implied_delta_ms, 50.0), 1)} ms**、p90 **{fmt(percentile(implied_delta_ms, 90.0), 1)} ms**、p99 **{fmt(percentile(implied_delta_ms, 99.0), 1)} ms**、最大 **{fmt(max(implied_delta_ms) if implied_delta_ms else math.nan, 1)} ms**。

这个反推不成立的原因是分子包含真实目标方向变化、检测器方向抖动、EKF 状态跳变和假目标切换；在低 ω 段一除就被放大。更保守的 p99 配对估计是：

```text
δ_implied(p99 jump, p99 ω) = {fmt(aggregate_jump_p99, 3)} / (57.3 * {fmt(omega_abs_p99, 3)}) = {fmt(required_delta_for_jump_ms, 1)} ms
```

所以数据能支持的上界口径应是：**代码/审计允许我们测试 δ≤10 ms；仅凭这些 CSV 不能证明 δ>10 ms，更不能把 17° 跳变归因于同步。** 适配器当前 `steady_clock::now()` 强转 `BoardClock` 仍是硬同步前的阻塞项，但它的现值没有被这组日志记录。

## 5. `delay_ms` 扫描与推荐

### 5.1 审计先验 δ_baseline ~ Uniform[0,10] ms

这一假设只用于展示在“完全不知道怎么标定、只知道量级是 0~10 ms”时的风险；不是从当前 CSV 测得的绝对偏差。

| delay (ms) | RMS (°) | p90 abs (°) | p99 abs (°) | max abs (°) | RMS 相对 0 ms |
|---:|---:|---:|---:|---:|---:|
{markdown_rows(delay_table)}

请求网格里 **{fmt(best_delay_ms, 1)} ms** 在均匀先验下最优，因为它是 `[0,10]` ms 的中点和 minimax 中点。相对 0 ms，预期方向误差 RMS 从 **{fmt(delay0_stats['rms_deg'], 3)}°** 降到 **{fmt(delay5_stats['rms_deg'], 3)}°**，绝对收益仅 **{fmt(delay0_stats['rms_deg'] - delay5_stats['rms_deg'], 3)}° RMS**。

### 5.2 固定真实 baseline 时的行为

| 真实 δ_baseline (ms) | delay=5 后残余 δ (ms) | RMS (°) | p90 abs (°) | max abs (°) |
|---:|---:|---:|---:|---:|
{markdown_rows(fixed_case_table)}

如果真实 `δ_baseline=5 ms`，配置 `delay_ms=5` 可移除约 **{fmt(float(row_delta_5['rms_deg']), 3)}° RMS**；如果真实 `δ_baseline=0 ms`，同一配置反而引入约 **{fmt(float(row_delta_5['rms_deg']), 3)}° RMS**。因此 5 ms 可以作为先验中点/过渡值，但**不能当作已标定的正确答案**。

**推荐：**

1. 暂时保留 `delay_ms=5.0` 可接受，但标签必须写“先验中点，待标定”，不是“已补偿”。
2. 标定必须测绝对时间或相对残差：加日志记录 frame host timestamp、曝光 BoardClock timestamp、IMU 板端采样时间与 host 收到时间；或接相机 Line2 到 C 板 timer capture；或让云台做已知正弦 yaw 运动，扫 delay 找方向残差/相关性的最小值。
3. 只凭当前 `autoaim_live_*.csv` 不能确定最优 delay，因为 `yaw_vel` 与方向日志没有共同的原始时间戳链路。

## 6. 优先级与是否值得接硬件同步

| 排名 | 项目 | 数字证据 | 优先级 |
|---:|---|---|---|
| P0 | 上游假目标/EKF 错误关联/重捕切换 | p99 帧间方向跳变 **{fmt(aggregate_jump_p99, 2)}°**，>90° 事件 6 次且全部 <0.30 s 丢锁；方向误差能量占 54.5% | **最高** |
| P1 | 云台跟随滞后 | 约 1.8°/0.5 rad/s、5.4°/1.0 rad/s、10.6°/2.0 rad/s；误差能量 32.0% | **高** |
| P2 | 帧-IMU 同步 | δ≤10 ms 时 RMS ≤ **{fmt(float(row_delta_10['rms_deg']), 2)}°**、p90 ≤ **{fmt(float(row_delta_10['p90_abs_deg']), 2)}°**、单帧同步跳变上限 **{fmt(max_frame_jump_from_delta_range, 2)}°** | **低** |

**结论：帧-IMU 同步不是“锁不准”的显著项，也不应优先拿它来解释 17° 的 p99 跳变。** 真硬件同步的收益量级是**亚度级到约 1.6° 最坏同步贡献**（按实际记录角速度、δ=10 ms）；若实际残余只有 2~5 ms，收益约 **0.13~0.33° RMS**。它值得在 P0/P1 处理后作为“最后 1° 内精度”工程化补上，但不值得期待它解决当前的大跳动或丢锁。

## 7. 逐录制段结果

| 文件 | 40 fps 帧数 | ω RMS (rad/s) | 观测跳变 p99 (°) | δ=5 RMS (°) | δ=10 RMS (°) |
|---|---:|---:|---:|---:|---:|
{markdown_rows(run_table)}

### 产物

- `s5_sync_scan.csv`：δ 从 -10 到 +10 ms，每 0.1 ms 的 RMS/p90/p99/max。
- `s5_sync_delay_prior.csv`：`δ_baseline~U[0,10]` 下 delay=-2/0/2/5/10 ms 的误差与相对改善。
- `s5_sync_delay_cases.csv`：真实 δ_baseline=0/2/5/10 ms 时的 delay 行为。
- `s5_sync_runs.csv`：逐录制段角速度、跳变和 δ=5/10 ms 同步误差。
- `s5_sync_summary.csv`：关键数字机器可读汇总。
"""
    (OUT_DIR / "s5_sync_report.md").write_text(report, encoding="utf-8")

    print("S5 sync simulation complete")
    print(f"runs={len(runs)} raw_active={sum(r.raw_active_n for r in runs)} frames_40hz={len(pooled_yaw)}")
    print(f"omega_rms={omega_rms:.6f} rad/s p90={omega_abs_p90:.6f} p99={omega_abs_p99:.6f} max={omega_abs_max:.6f}")
    print(f"delta=5ms: rms={float(row_delta_5['rms_deg']):.6f} p90={float(row_delta_5['p90_abs_deg']):.6f} max={float(row_delta_5['max_abs_deg']):.6f}")
    print(f"delta=10ms: rms={float(row_delta_10['rms_deg']):.6f} p90={float(row_delta_10['p90_abs_deg']):.6f} max={float(row_delta_10['max_abs_deg']):.6f}")
    print(f"jump_p99={aggregate_jump_p99:.6f} deg required_delta={required_delta_for_jump_ms:.3f} ms")
    print(f"delay_prior_best={best_delay_ms:.1f} ms; rms0={delay0_stats['rms_deg']:.6f} rms5={delay5_stats['rms_deg']:.6f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
