"""Is this real capture good enough to calibrate the DR axes? (goal section 30, executable form of the checklist)

The 2026-09-24 archive could calibrate exactly ONE of the axes that matter -- dropout -- and the other five
were missing for five *different* structural reasons, each of which is cheap to avoid at capture time but
impossible to repair afterwards.  A page of prose is easy to ignore at 2 a.m. in the lab, so the checklist
is a program: point it at a trial directory and it says which axes this capture can support and which it
cannot, with the reason.

    python scripts/check_capture_sufficiency.py --trial ../build_artifacts/autoaim_20260924_10px_kp18_22

Exit code 0 when at least one axis is calibratable, 2 when none is.

Whom it is for: whoever runs the next robot session.  The three things that unlock the missing axes:

1. run the fire control node (even at a low rate)      -> fire delay, bullet speed, dispersion
2. record a calibrated exposure timestamp on the same host clock as the IMU -> vision latency
3. log the velocity (or torque) command, not only position -> motor rate gain
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from adapt_real_archive import main as adapt_main                       # noqa: E402
from calibrate_dr_from_log import analyse, load_rows                    # noqa: E402

# axis -> (what the calibrator calls it, what a capture needs to have)
AXES = [
    ("dropout", "detections that fail mid-stream (ctrl/valid flag or emission gaps)"),
    ("camera_period_s", "a frame stream at its own cadence, not a republished heartbeat"),
    ("vision_latency_s", "exposure timestamp on the SAME host clock as the publish time"),
    ("fire_delay_s", "the fire control node running, with command and muzzle timestamps"),
    ("bullet_speed_mps", "a muzzle-speed measurement (or a known-speed measurement per shot)"),
    ("dispersion_mrad", "shot impact points, so aim and impact can be compared"),
    ("rate_gain", "a VELOCITY or torque command; differencing a position command is dominated by jitter"),
    ("range_m", "the target POSITION (or at least its range), not only the unit direction -- the logged "
                "command cannot substitute for it, see the note in FIELD_CAPTURE_CHECKLIST.md"),
]


def coverage(measured: dict, declared: dict) -> list[dict]:
    """Decide per axis, and never let "a number exists" stand in for "the number means this".

    The archive proved the distinction matters: its aim stream emits at 100 Hz, so
    camera_period_s came back with a clean 9.996 ms -- but that stream is the RMCS executor heartbeat,
    not the camera, so the number is not the camera cadence.  A program cannot infer provenance, so the
    capture has to declare it (a capture.json next to the trial) and the two axes whose meaning depends on
    provenance stay unavailable until it does.
    """

    frame_source = str(((declared or {}).get("frame_stream") or {}).get("source", "")).lower()
    rows = []
    for axis, needs in AXES:
        stat = measured.get(axis)
        ok = bool(stat) and int(stat.get("n", 0)) > 0
        note = ""
        if axis == "camera_period_s":
            # only a stream that IS the camera may report a camera period
            if frame_source != "camera":
                ok = False
                note = ("frame_stream.source is %r, not 'camera': the cadence of a republished heartbeat "
                        "is not the camera rate" % (frame_source or "undeclared"))
        if axis == "rate_gain" and ok:
            # a ratio whose spread swamps its mean is not a calibration, it is noise
            if abs(float(stat.get("mean", 0.0))) <= 2.0 * float(stat.get("std", 0.0)):
                ok = False
                note = "spread swamps the mean (mean %.3f vs std %.3f)" % (stat["mean"], stat["std"])
        rows.append({"axis": axis, "available": ok, "needs": needs, "note": note,
                     "n": int(stat.get("n", 0)) if stat else 0})
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--trial", required=True, help="directory of export_*.csv files")
    ap.add_argument("--json", action="store_true", help="print the report as JSON")
    ap.add_argument("--manifest", default=None,
                    help="provenance declaration; default is <trial>/capture.json when it exists.  Kept "
                         "separate because build_artifacts/ is git-ignored in this repo, so a declaration "
                         "for an archived trial lives under evaluation/reports/ instead")
    args = ap.parse_args(argv)

    trial = Path(args.trial)
    with tempfile.TemporaryDirectory() as tmp:
        events = Path(tmp) / "events.csv"
        rc = adapt_main(["--trial", str(trial), "--out", str(events)])
        if rc != 0:
            return rc
        measured = analyse(load_rows(events))
    declared = {}
    manifest = Path(args.manifest) if args.manifest else (trial / "capture.json")
    if manifest.exists():
        declared = json.loads(manifest.read_text(encoding="utf8"))
    rows = coverage(measured, declared)
    usable = [r for r in rows if r["available"]]
    report = {"trial": str(trial), "axes": rows, "usable": len(usable), "total": len(rows)}
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print("capture sufficiency for %s" % trial)
        print("  %-20s %-10s %s" % ("axis", "usable", "what a capture would need"))
        for r in rows:
            print("  %-20s %-10s %s" % (r["axis"], "yes" if r["available"] else "no", r["needs"]))
            if r.get("note"):
                print("  %-20s %-10s %s" % ("", "", "-> " + r["note"]))
        print()
        print("  %d of %d axes calibratable from this capture" % (len(usable), len(rows)))
        if not usable:
            print("  -> nothing to calibrate here; see the three capture requirements at the top")
    return 0 if usable else 2


if __name__ == "__main__":
    raise SystemExit(main())