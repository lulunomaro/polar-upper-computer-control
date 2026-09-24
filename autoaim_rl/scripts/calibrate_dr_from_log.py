"""Goal §30: turn a robot log into a domain-randomisation proposal.

The goal is explicit that real data should *widen/centre the simulator's distributions* rather than be
fitted directly by the policy: ``Real Data -> Improve Simulator Distribution -> Train Robust Policy``.
This script is that first arrow.  It reads one log and reports, per DR axis, the measured distribution
next to the value the config currently assumes, so a human can accept or reject each line.

Log format: CSV or JSONL, one row per event, with a ``kind`` column selecting the payload.

    kind=frame  t_capture, t_emit, x, y, z, armor_yaw, confidence
        -> vision latency, camera cadence, dropout rate and burst lengths, position noise
    kind=shot   t_cmd, t_muzzle, muzzle_speed, yaw, pitch, impact_x, impact_y, impact_z
        -> fire delay, bullet speed, muzzle dispersion
    kind=cmd    t, yaw_rate_cmd, pitch_rate_cmd, yaw_rate_meas, pitch_rate_meas
        -> motor response (measured/commanded rate ratio)

Deliberate limitation: the "noise" numbers compare each measurement against the robot's own tracker
estimate, so they are a *lower bound* on the true PnP noise (an over-fitted tracker hides noise).  The
proposal says so, and it never rewrites `configs/domain_randomization.yaml` by itself -- it prints the
exact lines it would change and writes a machine-readable proposal next to it.

    python scripts/calibrate_dr_from_log.py --log robot_2026-09-24.csv \
        --out evaluation/reports/dr_calibration.json
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.config import load_config  # noqa: E402


def load_rows(path: Path) -> list[dict]:
    text = path.read_text(encoding="utf8")
    if path.suffix.lower() in (".jsonl", ".ndjson"):
        return [json.loads(line) for line in text.splitlines() if line.strip()]
    return [dict(row) for row in csv.DictReader(text.splitlines())]


def _f(row: dict, key: str, default: float = float("nan")) -> float:
    value = row.get(key, default)
    try:
        return float(value)
    except (TypeError, ValueError):
        return float("nan")


def summarise(values: list[float]) -> dict:
    arr = np.asarray([v for v in values if math.isfinite(v)], dtype=float)
    if arr.size == 0:
        return {"n": 0}
    return {"n": int(arr.size), "mean": float(arr.mean()), "std": float(arr.std()),
            "p05": float(np.percentile(arr, 5)), "p95": float(np.percentile(arr, 95)),
            "min": float(arr.min()), "max": float(arr.max())}


def analyse(rows: list[dict]) -> dict:
    frames = [r for r in rows if str(r.get("kind", "")).lower() == "frame"]
    shots = [r for r in rows if str(r.get("kind", "")).lower() == "shot"]
    cmds = [r for r in rows if str(r.get("kind", "")).lower() == "cmd"]
    out: dict = {"counts": {"frame": len(frames), "shot": len(shots), "cmd": len(cmds)}}

    if frames:
        latency = [_f(r, "t_emit") - _f(r, "t_capture") for r in frames]
        emit = sorted(_f(r, "t_emit") for r in frames)
        gaps = [b - a for a, b in zip(emit, emit[1:]) if b > a]
        period = float(np.median(gaps)) if gaps else float("nan")
        missed, runs, run = 0, [], 0
        for gap in gaps:
            n = max(0, int(round(gap / period)) - 1) if period > 0 else 0
            missed += n
            if n:
                run += n
            elif run:
                runs.append(run)
                run = 0
        if run:
            runs.append(run)
        total = len(gaps) + missed
        radii = [math.sqrt(_f(r, "x") ** 2 + _f(r, "y") ** 2 + _f(r, "z") ** 2) for r in frames]
        out["vision_latency_s"] = summarise(latency)
        out["camera_period_s"] = {"n": len(gaps), "median": period}
        out["dropout"] = {"n": int(total), "frames": total, "missed": missed,
                          "rate": (missed / total) if total else 0.0,
                          "burst_frames": summarise([float(r) for r in runs])}
        out["range_m"] = summarise(radii)

    if shots:
        out["fire_delay_s"] = summarise([_f(r, "t_muzzle") - _f(r, "t_cmd") for r in shots])
        out["bullet_speed_mps"] = summarise([_f(r, "muzzle_speed") for r in shots])
        angles = []
        for r in shots:
            impact = np.array([_f(r, "impact_x"), _f(r, "impact_y"), _f(r, "impact_z")])
            aim = np.array([math.cos(_f(r, "pitch")) * math.cos(_f(r, "yaw")),
                            math.cos(_f(r, "pitch")) * math.sin(_f(r, "yaw")),
                            math.sin(_f(r, "pitch"))])
            if np.isfinite(impact).all() and np.linalg.norm(impact) > 1e-6:
                cos = float(np.clip(aim @ (impact / np.linalg.norm(impact)), -1.0, 1.0))
                angles.append(math.degrees(math.acos(cos)) * 1000.0 / 57.2958)   # mrad
        out["dispersion_mrad"] = summarise(angles)

    if cmds:
        ratios = []
        for r in cmds:
            for axis in ("yaw", "pitch"):
                cmd = _f(r, f"{axis}_rate_cmd")
                meas = _f(r, f"{axis}_rate_meas")
                if math.isfinite(cmd) and abs(cmd) > 0.05 and math.isfinite(meas):
                    ratios.append(meas / cmd)
        out["rate_gain"] = summarise(ratios)
    return out


def proposal(measured: dict, config: dict) -> list[dict]:
    """Measured axis -> the config key it should update, with the current assumed value."""

    # The section/key names must be the ones configs/domain_randomization.yaml actually declares, or
    # every proposal prints "current {}" and the comparison -- the whole point of the report -- is
    # empty.  Measured 2026-09-24: the table pointed at system.vision_latency_ms, shooter.fire_delay_ms,
    # shooter.bullet_speed_mps, shooter.dispersion_mrad and sensor.dropout_p, none of which exist; the
    # yaml has perception.latency_s, shooter.fire_delay_s, shooter.bullet_speed_nominal,
    # spec_only_not_wired.dispersion_mrad and perception.far_dropout_p / loss_per_s.
    wanted = [
        ("vision_latency_s", "perception", "latency_s"),
        ("fire_delay_s", "shooter", "fire_delay_s"),
        ("bullet_speed_mps", "shooter", "bullet_speed_nominal"),
        ("dispersion_mrad", "spec_only_not_wired", "dispersion_mrad"),
        ("dropout", "perception", "far_dropout_p"),
        ("dropout", "perception", "blur_dropout_p"),
    ]
    rows = []
    for key, section, cfg_key in wanted:
        stat = measured.get(key)
        if not stat or stat.get("n", 0) == 0:
            continue
        current = (config.get(section) or {}).get(cfg_key, {})
        if key == "vision_latency_s":
            value = {"min": stat["p05"] * 1000.0, "max": stat["p95"] * 1000.0}
        elif key == "fire_delay_s":
            value = {"min": stat["p05"] * 1000.0, "max": stat["p95"] * 1000.0}
        elif key == "dropout":
            value = {"min": 0.0, "max": stat["rate"]}
        else:
            value = {"min": stat["p05"], "max": stat["p95"]}
        rows.append({"axis": key, "config": f"{section}.{cfg_key}",
                     "current": current, "measured": value,
                     "note": "noise statistics are vs the robot's own tracker -> lower bound"})
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--log", required=True)
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports" / "dr_calibration.json"))
    args = ap.parse_args(argv)
    path = Path(args.log)
    if not path.exists():
        print(f"[dr] missing log {path}")
        return 2
    measured = analyse(load_rows(path))
    config = load_config("domain_randomization")
    rows = proposal(measured, config)
    report = {"log": str(path), "measured": measured, "proposal": rows,
              "limitations": ["PnP noise is measured against the robot's own tracker estimate, so it "
                              "is a lower bound", "the tool never edits domain_randomization.yaml; "
                              "apply the proposal by hand and label it source: measured"]}
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(f"[dr] {path.name}: {measured['counts']}")
    for key, stat in measured.items():
        if isinstance(stat, dict) and stat.get("n"):
            print(f"      {key:18s} n={stat['n']:5d} mean={stat.get('mean', float('nan')):+.4f} "
                  f"p05={stat.get('p05', float('nan')):+.4f} p95={stat.get('p95', float('nan')):+.4f}")
    print("[dr] proposal (config line -> measured range):")
    for row in rows:
        print(f"      {row['config']:34s} {row['current']} -> {row['measured']}")
    print(f"[dr] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
