"""Shadow mode: the RL sees real data and only writes a log (project goal §27).

Stage 1 on the robot is not "let the network drive".  It is: the traditional auto-aim drives the
gimbal exactly as before, the RL runs in parallel on the *same* PnP stream, and everything is
recorded so the two can be compared offline -- RL prediction error, RL stability, failure cases.
This module is that recorder.  It actuates nothing, by construction: it has no command output.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
from pathlib import Path
from typing import Iterable


@dataclass(frozen=True)
class ShadowRecord:
    t: float
    pnp_x: float
    pnp_y: float
    pnp_z: float
    pnp_armor_yaw: float
    pnp_confidence: float
    pnp_age_s: float
    traditional_yaw: float
    traditional_pitch: float
    rl_yaw: float
    rl_pitch: float
    rl_dx: float
    rl_dy: float
    rl_dz: float
    rl_fire: bool
    traditional_fire: bool
    actual_target_x: float = float("nan")
    actual_target_y: float = float("nan")
    actual_target_z: float = float("nan")
    # goal 27 asks for the *predicted point* of both systems, which is not the same thing as the RL
    # correction: rl_dx/dy/dz is a residual on top of PnP + lead (bounded by 0.5 m), so on its own it
    # cannot answer "where did each system think the target would be".  These carry the absolute aim
    # points (measurement + lead + delta for the RL side, the traditional solver's own point), which is
    # what the offline comparison and the section 30 calibration need.
    traditional_hit_x: float = float("nan")
    traditional_hit_y: float = float("nan")
    traditional_hit_z: float = float("nan")
    rl_hit_x: float = float("nan")
    rl_hit_y: float = float("nan")
    rl_hit_z: float = float("nan")

    # -- what each number means, so the offline analysis cannot misread the log ------------------
    def correction_m(self) -> float:
        """Length of the RL residual (this is NOT a prediction error)."""

        return ((self.rl_dx ** 2 + self.rl_dy ** 2 + self.rl_dz ** 2) ** 0.5)

    def disagreement_m(self) -> float:
        """Distance between the two systems' predicted points (nan when either is missing)."""

        return _distance3(self.rl_hit_x, self.rl_hit_y, self.rl_hit_z,
                          self.traditional_hit_x, self.traditional_hit_y, self.traditional_hit_z)

    def prediction_error(self) -> float:
        """RL predicted point against the true target -- the goal 27 "prediction error"."""

        return _distance3(self.rl_hit_x, self.rl_hit_y, self.rl_hit_z,
                          self.actual_target_x, self.actual_target_y, self.actual_target_z)


def _distance3(ax: float, ay: float, az: float,
               bx: float, by: float, bz: float) -> float:
    """Euclidean distance, nan when a point is missing (never a silent zero)."""

    import math

    values = (ax, ay, az, bx, by, bz)
    if not all(math.isfinite(v) for v in values):
        return float("nan")
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(values[:3], values[3:])))

class ShadowLogger:
    """Append-only JSONL recorder; never publishes anything to the robot."""

    def __init__(self, path: str | Path, flush_every: int = 200) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.flush_every = int(flush_every)
        self._handle = self.path.open("a", encoding="utf8")
        self._since_flush = 0
        self.records_written = 0

    def log(self, record: ShadowRecord) -> None:
        self._handle.write(json.dumps(asdict(record)) + "\n")
        self._since_flush += 1
        self.records_written += 1
        if self._since_flush >= self.flush_every:
            self._handle.flush()
            self._since_flush = 0

    def close(self) -> None:
        self._handle.flush()
        self._handle.close()

    def __enter__(self) -> "ShadowLogger":
        return self

    def __exit__(self, *exc) -> None:
        self.close()


def _finite(values) -> list[float]:
    """Keep only the finite entries, so a log without ground truth reports nan rather than 0."""

    import math

    return [float(v) for v in values if math.isfinite(float(v))]

def summarise(path: str | Path, max_difference_deg: float = 2.0) -> dict:
    """Offline comparison the goal asks for: RL prediction error, stability, disagreement."""

    records = [ShadowRecord(**json.loads(line))
               for line in Path(path).read_text(encoding="utf8").splitlines() if line.strip()]
    if not records:
        return {"records": 0}
    import math

    def angle_difference(a: float, b: float) -> float:
        return abs(math.degrees(a - b))

    yaw_diff = [angle_difference(r.rl_yaw, r.traditional_yaw) for r in records]
    pitch_diff = [angle_difference(r.rl_pitch, r.traditional_pitch) for r in records]
    fire_disagree = sum(1 for r in records if r.rl_fire != r.traditional_fire)
    # goal 27's own list: prediction error, stability, failure cases.  Each is nan when the log has
    # no ground truth (a shadow run on the robot without a measured truth), and never silently 0.
    err = _finite([r.prediction_error() for r in records])
    dis = _finite([r.disagreement_m() for r in records])
    corrections = [r.correction_m() for r in records]
    # stability: frame-to-frame change of the RL command, the "is it twitchy" number
    jerks = [abs(r.rl_yaw - p.rl_yaw) + abs(r.rl_pitch - p.rl_pitch)
             for p, r in zip(records, records[1:])]
    out = {
        "records": len(records),
        "mean_yaw_difference_deg": sum(yaw_diff) / len(yaw_diff),
        "p95_yaw_difference_deg": sorted(yaw_diff)[int(0.95 * (len(yaw_diff) - 1))],
        "mean_pitch_difference_deg": sum(pitch_diff) / len(pitch_diff),
        "p95_pitch_difference_deg": sorted(pitch_diff)[int(0.95 * (len(pitch_diff) - 1))],
        "fire_disagreement_frac": fire_disagree / len(records),
        "within_tolerance_frac": sum(1 for d in yaw_diff if d <= max_difference_deg) / len(records),
        "mean_correction_m": sum(corrections) / len(corrections),
        "p95_correction_m": sorted(corrections)[int(0.95 * (len(corrections) - 1))],
        "mean_rl_step_rad": (sum(jerks) / len(jerks)) if jerks else float("nan"),
        "p95_rl_step_rad": (sorted(jerks)[int(0.95 * (len(jerks) - 1))] if jerks else float("nan")),
        "prediction_error_m_mean": (sum(err) / len(err)) if err else float("nan"),
        "prediction_error_m_p95": (sorted(err)[int(0.95 * (len(err) - 1))] if err else float("nan")),
        "prediction_error_rows": len(err),
        "disagreement_m_mean": (sum(dis) / len(dis)) if dis else float("nan"),
        "disagreement_rows": len(dis),
    }
    return out
