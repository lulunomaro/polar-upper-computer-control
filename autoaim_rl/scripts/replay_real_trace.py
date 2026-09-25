"""Replay a real NUC trace through the exported actor -- goal §27 shadow mode on the machine's own logs.

`build_artifacts/aa_trace*.csv` (archived on this branch from the 2026-09-22..24 rounds) carries, at about
100 Hz: `t`, `yaw`, `pitch`, `yaw_vel`, `ref_yaw`, `ref_pitch`, `aim_mode`, `mode`, `out_active`, `err`,
`dx`, `dy`, `dz`, `ctrl`, `ff_yaw`.  **Measured 2026-09-24: `dx/dy/dz` is a UNIT direction, not an aim
point** -- every finite row of every archived trace has |d| = 1.000 to within 1e-3 (100 % of them), so the
target's RANGE is absent from the file.  The bridge's aim point relative to the robot is that direction
times a range the archive never recorded, and
`ctrl` is upstream validity.

This runs the exported policy over that stream exactly the way the deployment bridge would
(`deployment/pnp_bridge.py`): the observation is built by the shared `ObservationBuilder`, the GRU hidden
state is threaded, the analytic base is reconstructed from measurements, the ballistic solver turns the
corrected hit point into yaw/pitch references and the safety wrapper gates the trigger.  Nothing is
commanded anywhere -- this is the stage-1 shadow-mode measurement (§27), just replayed offline.

Documented approximations (the trace does not carry everything the sim does):

* **plate orientation**: the log has no `armor_yaw`, so the normal is reconstructed from the aim point's
  own motion -- perpendicular to its velocity, with the sign that faces the muzzle (a ring's plates do
  move tangentially).  Where the target is stationary the previous normal is held.
* **muzzle offset**: the trace positions are relative to the robot, the actor was trained with positions
  relative to the muzzle (~0.12 m).  The resulting bias is smaller than the corrections being measured.
* `ctrl <= 0.5` is treated as "no new frame": the bridge then holds its last measurement and the trigger
  is refused, which is what the real gate does.

    python scripts/replay_real_trace.py --trace build_artifacts/aa_trace_ab3_post.csv \
        --onnx exports/actor_v47_warmfire_s5.onnx --base-lead ring_track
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
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from deployment.pnp_bridge import PlateSample, PnpActorBridge  # noqa: E402


def geometry_warning(rows: list[dict]) -> str | None:
    """Return a warning when dx,dy,dz looks like a unit direction rather than a position.

    Feeding a unit vector where the observation expects metres tells the policy the target is 1 m away
    regardless of the truth, which is why an earlier replay of these files produced nonsense geometry.  The
    caller has to opt in explicitly (--allow-direction-only) so the numbers cannot be mistaken for a policy
    evaluation afterwards.
    """

    mags = [math.sqrt(r["dx"] ** 2 + r["dy"] ** 2 + r["dz"] ** 2) for r in rows
            if all(math.isfinite(r[k]) for k in ("dx", "dy", "dz"))]
    if not mags:
        return None
    near_one = sum(1 for m in mags if abs(m - 1.0) < 1e-3)
    if near_one / len(mags) > 0.95:
        return (f"{near_one}/{len(mags)} finite rows are unit-norm: dx,dy,dz is a DIRECTION, so the range "
                f"is missing from this file and the observation cannot be built faithfully")
    return None


def read_trace(path: Path, max_rows: int | None = None) -> list[dict]:
    rows = []
    with path.open("r", encoding="utf8", newline="") as handle:
        for row in csv.DictReader(handle):
            try:
                rows.append({
                    "t": float(row["t"]), "yaw": float(row["yaw"]), "pitch": float(row["pitch"]),
                    "yaw_vel": float(row.get("yaw_vel", 0.0) or 0.0),
                    "ref_yaw": float(row.get("ref_yaw", float("nan")) or float("nan")),
                    "ref_pitch": float(row.get("ref_pitch", float("nan")) or float("nan")),
                    "dx": float(row["dx"]), "dy": float(row["dy"]), "dz": float(row["dz"]),
                    "ctrl": float(row.get("ctrl", 1.0) or 0.0),
                    "out_active": float(row.get("out_active", 0.0) or 0.0),
                    "err": float(row.get("err", float("nan")) or float("nan")),
                })
            except (KeyError, TypeError, ValueError):
                continue
            if max_rows is not None and len(rows) >= max_rows:
                break
    return rows


def replay(path: Path, onnx: str, base_lead: str, max_rows: int | None = None,
           valid_threshold: float = 0.5, obs_out: Path | None = None,
           frame: str = "bore", allow_direction_only: bool = False) -> dict:
    rows = read_trace(path, max_rows)
    warning = geometry_warning(rows)
    if warning and not allow_direction_only:
        raise SystemExit(
            f"{path.name}: {warning}.\n"
            f"  The archived traces store a unit direction, so the observation cannot be built faithfully.\n"
            f"  The bridge refuses such a stream outright (it needs metres), so the output JSON now records\n"
            f"  that refusal instead of a nominal-scale run.  See FIELD_CAPTURE_CHECKLIST.md.")
    geometry_mode = "direction_only" if warning else "position"
    bridge = PnpActorBridge(onnx, base_lead=base_lead)
    bridge.reset()
    last_pos = None
    last_t = None
    normal_yaw = None
    norms, deltas, fires, clamps, fallbacks, reasons = [], [], 0, 0, 0, {}
    errs = []
    obs_rows = []
    for row in rows:
        t = row["t"]
        valid = row["ctrl"] > valid_threshold
        pos = np.array([row["dx"], row["dy"], row["dz"]], dtype=float)
        if frame == "bore" and np.isfinite(pos).all():
            # The NUC's upstream publishes the target in a *field* world frame
            # (`autoaim_bridge.compute_target`: yaw_world = atan2(dy,dx), cmd_yaw = state_yaw +
            # wrap(yaw_world - att_yaw)).  The trace logs `err` = that same wrap(yaw_world - att_yaw)
            # (the commanded joint angle minus the measured one), so the bearing of the target relative
            # to the *bore* is `err - state_yaw`, and with the chassis assumed level the elevation
            # relative to the bore is `atan2(dz, horiz) - state_pitch`.  Rebuilding the vector that way
            # produces the muzzle-centred, bore-forward frame the actor was trained on.
            rng = float(np.linalg.norm(pos))
            horiz = float(math.hypot(pos[0], pos[1]))
            if rng > 1e-6 and np.isfinite(row["err"]) and horiz > 1e-9:
                az_rel = math.atan2(math.sin(row["err"] - row["yaw"]), math.cos(row["err"] - row["yaw"]))
                elev_rel = math.atan2(pos[2], horiz) - row["pitch"]
                pos = rng * np.array([math.cos(elev_rel) * math.cos(az_rel),
                                      math.cos(elev_rel) * math.sin(az_rel),
                                      math.sin(elev_rel)])
        if not np.isfinite(pos).all() or float(np.linalg.norm(pos)) < 1e-3:
            valid = False
        if valid:
            if last_pos is not None and last_t is not None and t > last_t:
                vel = (pos - last_pos) / (t - last_t)
                speed = float(np.linalg.norm(vel[:2]))
                if speed > 0.05:                       # tangential motion -> normal perpendicular to it
                    yaw_a = math.atan2(vel[1], vel[0]) + math.pi / 2.0
                    for candidate in (yaw_a, yaw_a + math.pi):
                        normal = np.array([math.cos(candidate), math.sin(candidate), 0.0])
                        if float(normal @ (-pos)) > 0.0:   # the plate faces the robot
                            normal_yaw = candidate
                            break
            last_pos, last_t = pos, t
        sample = None
        if valid:
            conf = float(np.clip(1.0 - float(np.linalg.norm(pos)) / 12.0, 0.05, 0.99))
            sample = PlateSample(position=pos, armor_yaw=float(normal_yaw or 0.0), confidence=conf,
                                 capture_t=t)
        # In bore mode the target vector is already expressed relative to the bore, so the gimbal's own
        # angles enter the observation as zero -- the same convention as the twin, where the gimbal starts
        # centred and the target sits ahead.  Feeding the raw joint angle (which ranges over +-pi on the
        # robot, e.g. 3.13 rad in this trace) puts the yaw channel far outside anything the actor saw in
        # training: the normaliser multiplies it by 1/angle_scale and the clip saturates at 5, which is
        # one of the reasons the first replay produced clamped corrections.  The joint *rate* is
        # frame-independent and is kept.
        gimbal_yaw, gimbal_pitch = (0.0, 0.0) if frame == "bore" else (row["yaw"], row["pitch"])
        try:
            cmd = bridge.step(t, sample, yaw=gimbal_yaw, pitch=gimbal_pitch, yaw_rate=row["yaw_vel"])
        except ValueError as exc:
            # The bridge's position-sanity guard (added after this script) refuses a direction-only stream
            # outright, so the old "run it anyway under --allow-direction-only" path can no longer produce
            # numbers.  Record the refusal as the artifact instead of crashing: that is the honest result,
            # and it names what the field capture has to add (a metric range).
            return {"trace": str(path), "rows": len(rows), "geometry": geometry_mode,
                    "replay": "refused", "refusal": str(exc),
                    "policy_numbers": None,
                    "geometry_note": ("the trace stores a unit direction with no range; the bridge refuses "
                                      "it, so no policy numbers exist for this file -- see "
                                      "FIELD_CAPTURE_CHECKLIST.md for the range column the capture needs")}
        obs_rows.append(np.asarray(cmd.obs, dtype=float))
        deltas.append(float(np.abs(cmd.delta).max()))
        fires += int(cmd.fire)
        norms.append(float(np.abs(bridge.hidden[0]).max()) if bridge.hidden else 0.0)
        reasons[cmd.reason] = reasons.get(cmd.reason, 0) + 1
        if np.isfinite(row["err"]):
            errs.append(row["err"])
    if obs_out is not None and obs_rows:
        np.save(obs_out, np.asarray(obs_rows, dtype=float))
    return {
        "trace": str(path), "rows": len(rows),
        "valid_fraction": float(np.mean([1.0 if r["ctrl"] > valid_threshold else 0.0 for r in rows]))
        if rows else 0.0,
        "delta_abs_max_mean": float(np.mean(deltas)) if deltas else float("nan"),
        "delta_abs_max_p95": float(np.percentile(deltas, 95)) if deltas else float("nan"),
        "delta_abs_max_max": float(np.max(deltas)) if deltas else float("nan"),
        "fire_requests": int(fires), "fire_rate": float(fires / max(len(rows), 1)),
        "reasons": reasons,
        "hidden_norm_max": float(np.max(norms)) if norms else float("nan"),
        "log_err_median_deg": float(np.rad2deg(np.median(errs))) if errs else float("nan"),
        "geometry": geometry_mode,
        "geometry_note": (None if geometry_mode == "position" else
                          "dx,dy,dz is a unit direction scaled by an UNKNOWN range: these numbers are not "
                          "a policy evaluation and must not be quoted as one"),
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--trace", nargs="+", required=True)
    ap.add_argument("--onnx", default=str(ROOT / "exports" / "actor.onnx"))
    ap.add_argument("--base-lead", default="ring_track", choices=("ring_track", "ring", "cv", "none"))
    ap.add_argument("--max-rows", type=int, default=None)
    ap.add_argument("--obs-out", default=None,
                    help="write the 21-dim observation matrix (npy) for channel-wise comparison")
    ap.add_argument("--frame", default="bore", choices=("bore", "world"),
                    help="how to read dx,dy,dz: 'bore' (default) converts the NUC's field-world vector "
                         "into the actor's muzzle-centred bore frame using the logged joint angles and "
                         "the bridge's own `err = wrap(yaw_world - att_yaw)` relation; 'world' takes the "
                         "columns at face value (what the first replay attempt did, and it saturates)")
    ap.add_argument("--allow-direction-only", action="store_true",
                    help="skip this script's own refusal.  The *bridge* still refuses a direction-only "
                         "stream (it needs metres), so the run records that refusal as the artefact "
                         "instead of producing numbers under a nominal scale")
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)
    reports = []
    print(f"{'trace':34s} {'rows':>6s} {'valid':>6s} {'|d|mean':>8s} {'|d|p95':>7s} {'|d|max':>7s} "
          f"{'fires':>6s} {'hidden':>7s}")
    for trace in args.trace:
        path = Path(trace)
        if not path.exists():
            print(f"{path.name:34s} missing")
            continue
        obs_out = (Path(args.obs_out) if args.obs_out and len(args.trace) == 1
                   else None)
        report = replay(path, args.onnx, args.base_lead, args.max_rows, obs_out=obs_out,
                        allow_direction_only=args.allow_direction_only,
                        frame=args.frame)
        reports.append(report)
        if report.get("replay") == "refused":
            print(f"{path.name:34s} {report['rows']:6d} REFUSED: {report['refusal'][:90]}")
            continue
        print(f"{path.name:34s} {report['rows']:6d} {report['valid_fraction']:6.2f} "
              f"{report['delta_abs_max_mean']:8.3f} {report['delta_abs_max_p95']:7.3f} "
              f"{report['delta_abs_max_max']:7.3f} {report['fire_requests']:6d} "
              f"{report['hidden_norm_max']:7.2f}")
    out = Path(args.out) if args.out else (ROOT / "evaluation" / "reports" / "real_trace_replay.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(reports, indent=2) + "\n", encoding="utf8")
    print(f"[replay] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
