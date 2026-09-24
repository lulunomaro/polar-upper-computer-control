"""Convert ROS 2 `GimbalState` YAML echo logs into timestamped CSV.

Usage: python analysis/export_gimbal_state_echo.py INPUT.log OUTPUT.csv
"""

import argparse
import csv
import re
from pathlib import Path


FIELDS = (
    "yaw", "pitch", "yaw_velocity", "pitch_velocity", "ref_yaw", "ref_pitch",
    "aim_mode", "mode", "initialized", "output_enabled", "output_armed",
    "output_active", "joint_yaw", "joint_pitch",
)
SCALAR = re.compile(r"^([a-z_]+):\s*(.*?)\s*$", re.MULTILINE)
STAMP = re.compile(r"\bstamp:\s*\n\s*sec:\s*(\d+)\s*\n\s*nanosec:\s*(\d+)")


def export(source: Path, destination: Path) -> int:
    rows = []
    for block in source.read_text(encoding="utf-8").split("---"):
        stamp = STAMP.search(block)
        if not stamp:
            continue
        values = dict(SCALAR.findall(block))
        if any(name not in values for name in FIELDS):
            raise ValueError(f"Incomplete GimbalState at stamp {stamp.group(1)}")
        timestamp_ns = int(stamp.group(1)) * 1_000_000_000 + int(stamp.group(2))
        rows.append({"ros_stamp_ns": timestamp_ns, **{name: values[name] for name in FIELDS}})
    if not rows:
        raise ValueError(f"No GimbalState messages in {source}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open("w", encoding="utf-8", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=("ros_stamp_ns", *FIELDS))
        writer.writeheader()
        writer.writerows(rows)
    return len(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    print(f"{export(args.source, args.destination)} rows -> {args.destination}")
