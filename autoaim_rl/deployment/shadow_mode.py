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

    def prediction_error(self) -> float:
        """Distance between the RL aim point and the traditional one (metres)."""

        return ((self.rl_dx ** 2 + self.rl_dy ** 2 + self.rl_dz ** 2) ** 0.5)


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
    return {
        "records": len(records),
        "mean_yaw_difference_deg": sum(yaw_diff) / len(yaw_diff),
        "p95_yaw_difference_deg": sorted(yaw_diff)[int(0.95 * (len(yaw_diff) - 1))],
        "mean_pitch_difference_deg": sum(pitch_diff) / len(pitch_diff),
        "p95_pitch_difference_deg": sorted(pitch_diff)[int(0.95 * (len(pitch_diff) - 1))],
        "fire_disagreement_frac": fire_disagree / len(records),
        "within_tolerance_frac": sum(1 for d in yaw_diff if d <= max_difference_deg) / len(records),
    }
