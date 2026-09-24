"""The real log's aim direction -> gimbal command mapping, fitted from the archived trial data.

This closes a blocker recorded in REAL_TRACE_REPLAY_20260924.md: the older aa_trace*.csv files could not
be replayed because their frame definition was unknown and no attitude channel was recorded, so two
guessed transforms both reconstructed behind the muzzle.  The 2026-09-24 archive adds
build_artifacts/autoaim_20260924_10px_kp18_22/export_{aim,state,diagnostics,command}.csv, which carry
the gimbal command next to the aim direction, so the mapping can be MEASURED instead of guessed:

    yaw:   cmd_yaw   = +1.0016 * atan2(dy, dx)            - 82.52 deg  (p95 residual 0.45 deg, R2 1.0000)
    pitch: cmd_pitch = -1.0266 * atan2(dz, hypot(dx, dy)) -  7.06 deg  (p95 residual 0.31 deg)

So dx,dy,dz is a unit WORLD direction (median |d| = 1.00000 over 3836 finite ctrl>0.5 rows); the yaw
offset is the per-session zero-lock constant and the pitch sign is the documented "positive pitch = nose
down" convention.  Three candidate channels were compared and the gimbal command channel is the only one
that fits: state.yaw needs a 0.94 slope with a 14.9 deg residual, and state.ref_yaw does not track the
direction at all.
"""

from __future__ import annotations

import csv
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]            # .../polar-upper-computer-control
TRIAL = REPO / "build_artifacts" / "autoaim_20260924_10px_kp18_22"


def _load(name):
    rows = []
    with (TRIAL / name).open(encoding="utf8", newline="") as fh:
        for r in csv.DictReader(fh):
            try:
                rows.append((int(r["bag_ns"]), r))
            except (KeyError, ValueError, TypeError):
                continue
    rows.sort()
    return rows


def _series(rows, key):
    return np.array([float(r.get(key, "nan") or "nan") for _, r in rows])


def _join(aim_times, rows):
    times = np.array([r[0] for r in rows], dtype=np.int64)
    idx = np.clip(np.searchsorted(times, aim_times), 1, len(times) - 1)
    left, right = times[idx - 1], times[idx]
    take = np.abs(left - aim_times) <= np.abs(right - aim_times)
    return np.where(take, idx - 1, idx)


def _fit():
    aim = _load("export_aim.csv")
    diag = _load("export_diagnostics.csv")
    times = np.array([r[0] for r in aim], dtype=np.int64)
    jd = _join(times, diag)
    dx, dy, dz = (_series(aim, k) for k in ("dx", "dy", "dz"))
    ctrl = _series(aim, "ctrl")
    usable = np.isfinite(dx) & np.isfinite(dy) & np.isfinite(dz) & (ctrl > 0.5)
    yaw_world = np.degrees(np.arctan2(dy[usable], dx[usable]))
    elev = np.degrees(np.arctan2(dz[usable], np.hypot(dx[usable], dy[usable])))
    cmd_yaw = np.degrees(_series(diag, "cmd_yaw")[jd][usable])
    cmd_pitch = np.degrees(_series(diag, "cmd_pitch")[jd][usable])
    return usable, dx, dy, dz, yaw_world, elev, cmd_yaw, cmd_pitch


def test_the_direction_is_a_unit_vector():
    usable, dx, dy, dz, *_ = _fit()
    norm = np.hypot(np.hypot(dx[usable], dy[usable]), dz[usable])
    assert abs(float(np.median(norm)) - 1.0) < 1e-4


def test_yaw_command_is_the_world_yaw_up_to_a_session_offset():
    usable, _, _, _, yaw_world, _, cmd_yaw, _ = _fit()
    assert int(usable.sum()) > 3000
    slope, offset = np.polyfit(yaw_world, cmd_yaw, 1)
    residual = cmd_yaw - (slope * yaw_world + offset)
    assert abs(slope - 1.0) < 0.02, slope
    assert float(np.percentile(np.abs(residual), 95)) < 1.0


def test_pitch_command_is_the_negated_elevation_up_to_a_session_offset():
    usable, _, _, _, _, elev, _, cmd_pitch = _fit()
    slope, offset = np.polyfit(elev, cmd_pitch, 1)
    residual = cmd_pitch - (slope * elev + offset)
    # the documented convention is positive pitch = nose down, so the sign flips
    assert abs(slope + 1.0) < 0.05, slope
    assert float(np.percentile(np.abs(residual), 95)) < 1.0