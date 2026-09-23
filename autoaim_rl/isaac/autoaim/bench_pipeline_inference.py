"""Offline policy-only latency benchmark with independently sampled geometry.

No ROS, robot output, camera, detector, or Isaac. Simulated tick spacing is NOT a
measurement of real-time scheduler performance or tracking accuracy on the NUC.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim2real"))
from autoaim_pipeline import AutoAimPipeline


def benchmark(policy, seconds=10.0, control_hz=100.0, perception_hz=60.0):
    if not all(np.isfinite(x) and x > 0 for x in (seconds, control_hz, perception_hz)):
        raise ValueError("duration and frequencies must be positive and finite")
    if seconds * control_hz < 2:
        raise ValueError("benchmark requires at least two control ticks")
    pipe = AutoAimPipeline(None, str(policy))
    latency = []
    frames = 0
    max_rates = [0., 0.]
    for k in range(int(seconds * control_hz)):
        t = k / control_hz
        while frames / perception_hz <= t:
            stamp = frames / perception_hz
            # A small lateral motion is sufficient to exercise association/velocity.
            pipe.observe_positions([np.array([5., .1 * np.sin(stamp), .2])],
                                   stamp, yaw=0., pitch=0.)
            frames += 1
        start = time.perf_counter()
        cmd = pipe.command(t, yaw=0., pitch=0.)
        latency.append((time.perf_counter() - start) * 1000.)
        if not np.isfinite([cmd.yaw_rate, cmd.pitch_rate]).all():
            raise AssertionError("nonfinite output")
        max_rates = [max(max_rates[0], abs(cmd.yaw_rate)),
                     max(max_rates[1], abs(cmd.pitch_rate))]
    # Continue policy ticks without any new perception and check the expiry gate.
    stale = pipe.command(seconds + pipe.hold_s + .01, 0., 0.)
    assert not stale.tracking and not stale.fire
    assert stale.yaw_rate == stale.pitch_rate == 0.
    warm = np.array(latency[1:])
    return {
        "policy": Path(policy).name,
        "sha256": hashlib.sha256(Path(policy).read_bytes()).hexdigest(),
        "control_ticks": len(latency), "perception_frames": frames,
        "simulated_control_hz": control_hz, "simulated_perception_hz": perception_hz,
        "control_ms_median": float(np.median(warm)),
        "control_ms_p95": float(np.percentile(warm, 95)),
        "control_ms_max": float(warm.max()), "first_tick_ms": latency[0],
        "ticks_over_10ms": int((warm > 10.).sum()),
        "fifo_frames": len(pipe.fifo), "stale_gate_passed": True,
        "max_abs_rates_rad_s": max_rates,
        "scope": "Desktop offline latency only; excludes ROS, detector, capture and plant.",
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--policy", type=Path,
                    default=ROOT / "deploy" / "autoaim_actor_isaac_rl_v13.onnx")
    ap.add_argument("--seconds", type=float, default=10.)
    ap.add_argument("--output", type=Path)
    args = ap.parse_args()
    result = benchmark(args.policy, seconds=args.seconds)
    payload = json.dumps(result, indent=2, allow_nan=False)
    print(payload)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(payload + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
