"""Persistent, hot-reloadable post-ballistic aim adjustment.

Offsets are in degrees and are applied once, after RMCS solves the trajectory.
This module is the sole writer/reader of the persisted adjustment file; the
web page changes it through the bridge's ROS parameters, while this CLI allows
manual +1/-2 adjustments without editing YAML or restarting the robot.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import tempfile
from dataclasses import asdict, dataclass
from pathlib import Path


DEFAULT_PATH = Path(os.environ.get(
    "SENTRY_BALLISTIC_CONFIG", "/data/autoaim/ballistic_adjust.json"))
MODES = ("single", "multi_ekf")
MAX_OFFSET_DEG = 5.0


@dataclass(frozen=True)
class Adjustment:
    yaw_deg: float = 0.0
    pitch_deg: float = 0.0
    mode: str = "single"

    def validated(self) -> "Adjustment":
        for name in ("yaw_deg", "pitch_deg"):
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"{name} must be finite")
            if abs(value) > MAX_OFFSET_DEG:
                raise ValueError(f"{name} must be within ±{MAX_OFFSET_DEG} degrees")
        if self.mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}")
        return self


def load(path: Path = DEFAULT_PATH) -> Adjustment:
    try:
        with path.open(encoding="utf-8") as stream:
            data = json.load(stream)
    except FileNotFoundError:
        return Adjustment()
    if not isinstance(data, dict) or set(data) != {"yaw_deg", "pitch_deg", "mode"}:
        raise ValueError("invalid ballistic adjustment file")
    return Adjustment(**data).validated()


def save(adjustment: Adjustment, path: Path = DEFAULT_PATH) -> None:
    adjustment.validated()
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, name = tempfile.mkstemp(prefix=".ballistic-", suffix=".json", dir=path.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            json.dump(asdict(adjustment), stream, ensure_ascii=False, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(name, path)
    finally:
        if os.path.exists(name):
            os.unlink(name)


def apply(yaw_rad: float, pitch_rad: float, adjustment: Adjustment) -> tuple[float, float]:
    """Apply the persisted hit-point offset to a solved angular command."""
    adjustment.validated()
    return (yaw_rad + math.radians(adjustment.yaw_deg),
            pitch_rad + math.radians(adjustment.pitch_deg))


def main() -> None:
    parser = argparse.ArgumentParser(description="Adjust RoboMaster hit point in degrees")
    parser.add_argument("--file", type=Path, default=DEFAULT_PATH)
    parser.add_argument("--yaw", type=float, help="set absolute yaw offset in degrees")
    parser.add_argument("--pitch", type=float, help="set absolute pitch offset in degrees")
    parser.add_argument("--yaw-add", type=float, default=0.0, help="add degrees; e.g. +1")
    parser.add_argument("--pitch-add", type=float, default=0.0, help="add degrees; e.g. +2")
    parser.add_argument("--mode", choices=MODES)
    args = parser.parse_args()
    current = load(args.file)
    updated = Adjustment(
        yaw_deg=(current.yaw_deg if args.yaw is None else args.yaw) + args.yaw_add,
        pitch_deg=(current.pitch_deg if args.pitch is None else args.pitch) + args.pitch_add,
        mode=args.mode or current.mode,
    ).validated()
    if any((args.yaw is not None, args.pitch is not None, args.yaw_add,
            args.pitch_add, args.mode is not None)):
        save(updated, args.file)
    print(json.dumps(asdict(updated), ensure_ascii=False))


if __name__ == "__main__":
    main()
