"""Inventory the archived real-robot CSVs, with hashes and original headers.

Usage: python analysis/build_rl_dr_manifest.py
"""

import csv
import hashlib
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "build_artifacts"
OUTPUT = DATA / "RL_DR_MANIFEST.csv"


def main() -> None:
    entries = []
    for path in sorted(DATA.rglob("*.csv")):
        if path == OUTPUT or "librmcs-src" in path.parts:
            continue
        digest = hashlib.sha256()
        with path.open("rb") as data:
            for chunk in iter(lambda: data.read(1024 * 1024), b""):
                digest.update(chunk)
        with path.open("r", encoding="utf-8-sig", errors="replace", newline="") as data:
            header = next(csv.reader(data), [])
        entries.append((path.relative_to(ROOT).as_posix(), path.stat().st_size,
                        digest.hexdigest(), "|".join(header)))
    with OUTPUT.open("w", encoding="utf-8", newline="") as data:
        writer = csv.writer(data)
        writer.writerow(("path", "bytes", "sha256", "columns_pipe_separated"))
        writer.writerows(entries)
    print(f"{len(entries)} CSV files -> {OUTPUT}")


if __name__ == "__main__":
    main()
