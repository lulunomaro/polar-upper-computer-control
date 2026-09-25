"""Re-run the plant-characterisation sweeps the section 21/30 analyses cite.

``PLANT_SHAPE_20260924.md`` quotes ``mujoco_trim_{0,+-2,+-4,+-6}.json``,
``mujoco_trim_deliv_{0,-1,-2,-3}.json`` and ``mujoco_loopdamping_{1.0,0.6,0.4}.json``.  Those were produced
by ad-hoc ``sim2sim_eval.py`` calls with no generator in the tree, so refreshing them after a harness fix
meant guessing the parameters; they were measured back out of the artifacts (6 s, seeds 0-2, 5 m, ring_track,
spin 10 for the trim families and spins 0/10/20 for the loop-damping family) and are this script.

    python scripts/rerun_plant_sweeps.py
"""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "evaluation" / "reports"

LATENCY_MS = [0.0, 30.0, 60.0, 90.0, 120.0]            # spin 0/10, baseline policy, 5 m
TRIM = [0.0, 2.0, 4.0, 6.0, -2.0, -4.0, -6.0]          # loop_damping 0.4, spin 10
TRIM_DELIV = [0.0, -1.0, -2.0, -3.0]                   # loop_damping 1.0, spin 10
LOOP = [(1.0, "1.0"), (0.6, "0.6"), (0.4, "0.4")]      # spins 0/10/20, trim 0; the historical
                                                       # file names keep the trailing zero


def run(out_name: str, spins: list[float], trim: float, loop: float | None) -> None:
    command = [sys.executable, str(ROOT / "simsim_mujoco" / "sim2sim_eval.py"),
               "--policy", "onnx", "--onnx", str(ROOT / "exports" / "actor.onnx"),
               "--spins", *[str(s) for s in spins], "--seconds", "6", "--seeds", "0", "1", "2",
               "--base_lead", "ring_track", "--elevation_trim_deg", str(trim),
               "--out", str(REPORTS / out_name)]
    if loop is not None:
        command += ["--loop_damping", str(loop)]
    print(f"[sweep] {out_name}", flush=True)
    subprocess.run(command, check=True, stdout=subprocess.DEVNULL)


def run_latency() -> None:
    """``mujoco_latency_sensitivity.json``: the section 21 latency-sensitivity item.

    Schema and protocol come from the artifact itself (baseline policy, spins 0/10, 6 s, 5 m, 30 Hz camera,
    one run per latency per spin -- the file stores single runs, not seed means).
    """

    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    from simsim_mujoco.sim2sim_eval import BaselinePolicy, run_scenario
    results: dict = {}
    for latency in LATENCY_MS:
        entry: dict = {}
        for spin in (0.0, 10.0):
            policy = BaselinePolicy()
            outcome = run_scenario(spin, policy, seconds=6.0, seed=0, distance_m=5.0,
                                   base_lead="ring_track", camera_hz=30.0, latency_ms=latency)
            entry[f"spin_{spin:g}"] = round(float(outcome["hit_rate"]), 3)
            entry[f"shots_{spin:g}"] = int(outcome["shots"])
        results[f"{latency:g}ms"] = entry
        print(f"[sweep] latency {latency:g} ms {entry}", flush=True)
    payload = {"policy": "baseline_delta0", "engine": "mujoco", "seconds": 6, "camera_hz": 30,
               "results": results}
    (REPORTS / "mujoco_latency_sensitivity.json").write_text(
        json.dumps(payload, indent=2) + "\n", encoding="utf8")


def main() -> int:
    run_latency()
    for trim in TRIM:
        run(f"mujoco_trim_{trim:g}.json", [10.0], trim, 0.4)
    for trim in TRIM_DELIV:
        run(f"mujoco_trim_deliv_{trim:g}.json", [10.0], trim, 1.0)
    for loop, label in LOOP:
        run(f"mujoco_loopdamping_{label}.json", [0.0, 10.0, 20.0], 0.0, loop)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
