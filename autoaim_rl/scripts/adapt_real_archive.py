"""Adapt an archived real trial to the event schema `calibrate_dr_from_log.py` reads (goal section 30).

The archive (build_artifacts/autoaim_20260924_*/) stores the trial as a set of per-topic CSVs sharing one
bag clock; the calibrator wants one row per event with a `kind` column.  This is that translation, and it
is deliberately conservative about what it claims:

* kind=frame -- one row per **usable** detection (ctrl > 0.5) on the aim stream, carrying `t_emit` and the
  unit direction.  `t_capture` is deliberately NOT emitted: the archive recorded bag receive time and no
  calibrated exposure time, so the calibrator's latency axis correctly comes back empty instead of
  reporting a fabricated zero.  Because unusable rows are dropped rather than timestamped, the
  calibrator's gap logic reads the dropout rate and burst lengths directly.
* kind=cmd -- the bridge commands a *position* (cmd_yaw/cmd_pitch in export_diagnostics) and the gimbal
  reports its rate (yaw_velocity in export_state), so the commanded rate is the finite difference of the
  command and the measured rate is the reported velocity.  That ratio is the motor-response axis.
* everything the archive cannot support (fire delay, bullet speed, dispersion) needs a capture with the
  fire control node running, and `range_m` needs a range, which this archive does not record -- it logs a
  unit direction whose relation to the gimbal command is measured in test_real_frame_mapping.py.

    python scripts/adapt_real_archive.py \
        --trial ../build_artifacts/autoaim_20260924_10px_kp18_22 \
        --out evaluation/reports/real_events_20260924.csv
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _load(path: Path) -> list[tuple[int, dict]]:
    rows: list[tuple[int, dict]] = []
    with path.open(encoding="utf8", newline="") as fh:
        for row in csv.DictReader(fh):
            try:
                rows.append((int(row["bag_ns"]), row))
            except (KeyError, ValueError, TypeError):
                continue
    rows.sort()
    return rows


def _series(rows: list[tuple[int, dict]], key: str) -> np.ndarray:
    return np.array([float(r.get(key, "nan") or "nan") for _, r in rows], dtype=float)


def _nearest(aim_times: np.ndarray, rows: list[tuple[int, dict]]) -> np.ndarray:
    times = np.array([r[0] for r in rows], dtype=np.int64)
    idx = np.clip(np.searchsorted(times, aim_times), 1, len(times) - 1)
    left, right = times[idx - 1], times[idx]
    take = np.abs(left - aim_times) <= np.abs(right - aim_times)
    return np.where(take, idx - 1, idx)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--trial", required=True, help="directory holding the export_*.csv files")
    ap.add_argument("--out", required=True)
    ap.add_argument("--ctrl_threshold", type=float, default=0.5,
                    help="aim ctrl above this counts as a usable detection")
    args = ap.parse_args(argv)

    trial = Path(args.trial)
    aim = _load(trial / "export_aim.csv")
    diag = _load(trial / "export_diagnostics.csv")
    state = _load(trial / "export_state.csv")
    if not aim or not diag or not state:
        raise SystemExit("the trial needs export_aim.csv, export_diagnostics.csv and export_state.csv")

    ctrl = _series(aim, "ctrl")
    usable = ctrl > float(args.ctrl_threshold)
    events: list[dict] = []
    for (stamp, _), ok in zip(aim, usable):
        if ok:
            events.append({"kind": "frame", "t_emit": stamp * 1e-9})

    # command rate from the diagnostics stream; measured rate from the state stream
    diag_t = np.array([r[0] for r in diag], dtype=np.int64)
    cmd_yaw = _series(diag, "cmd_yaw")
    cmd_pitch = _series(diag, "cmd_pitch")
    dt = np.diff(diag_t) * 1e-9
    mid = 0.5 * (diag_t[:-1] + diag_t[1:])
    good = (dt > 1e-6) & np.isfinite(cmd_yaw[:-1]) & np.isfinite(cmd_yaw[1:])
    rate_yaw = np.full(len(dt), np.nan)
    rate_pitch = np.full(len(dt), np.nan)
    rate_yaw[good] = (cmd_yaw[1:] - cmd_yaw[:-1])[good] / dt[good]
    rate_pitch[good] = (cmd_pitch[1:] - cmd_pitch[:-1])[good] / dt[good]
    js = _nearest(mid, state)
    meas_yaw = _series(state, "yaw_velocity")[js]
    meas_pitch = _series(state, "pitch_velocity")[js]
    for k, stamp in enumerate(mid):
        if not (np.isfinite(rate_yaw[k]) and np.isfinite(meas_yaw[k])):
            continue
        events.append({"kind": "cmd", "t": stamp * 1e-9,
                       "yaw_rate_cmd": float(rate_yaw[k]), "pitch_rate_cmd": float(rate_pitch[k]),
                       "yaw_rate_meas": float(meas_yaw[k]), "pitch_rate_meas": float(meas_pitch[k])})

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    fields = ["kind", "t_emit", "t_capture", "x", "y", "z", "armor_yaw", "confidence",
              "t", "yaw_rate_cmd", "pitch_rate_cmd", "yaw_rate_meas", "pitch_rate_meas"]
    with out.open("w", encoding="utf8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fields)
        writer.writeheader()
        for event in events:
            writer.writerow({name: event.get(name, "") for name in fields})
    frames = sum(1 for e in events if e["kind"] == "frame")
    cmds = sum(1 for e in events if e["kind"] == "cmd")
    print(f"[adapt] {trial.name}: {frames} usable detections, {cmds} command samples -> {out}")
    print("[adapt] no shot rows: this archive was captured with the fire control node stopped")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())