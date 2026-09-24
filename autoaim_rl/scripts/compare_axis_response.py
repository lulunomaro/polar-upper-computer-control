"""Goal §21: motor / axis response difference between the twin and the MuJoCo plant.

    python scripts/compare_axis_response.py --step_rad 0.2

The twin replaces the PID + motor chain with the *measured* closed-loop lag (0.8-1.9 Hz, recorded in
``configs/domain_randomization.yaml``); MuJoCo and Isaac run the real two-loop PID from
``control/pid.py`` against a rigid-body plant.  §21 asks for the difference, so this drives the same
0.2 rad step in both and reports rise time, overshoot and steady-state error.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from common.config import load_config                       # noqa: E402
from control.pid import GimbalPid                           # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv  # noqa: E402
from simsim_mujoco.gimbal_model import MuJoCoGimbal         # noqa: E402


def metrics(t: np.ndarray, y: np.ndarray, target: float) -> dict:
    y = np.asarray(y, dtype=float)
    reached = np.argmax(y >= 0.9 * target) if np.any(y >= 0.9 * target) else None
    rise = float(t[reached]) if reached is not None else float("nan")
    settle = 0.98 * target
    settled = np.where(y >= settle)[0]
    settle_time = float(t[settled[0]]) if settled.size else float("nan")
    return {"rise_time_90_s": rise, "settle_time_98_s": settle_time,
            "overshoot_frac": float(max(0.0, (y.max() - target) / target)),
            "final_error_rad": float(target - y[-1])}


def twin_step(step: float, seconds: float, dt: float, bandwidth_hz: float | None = None,
              damping_ratio: float | None = None) -> dict:
    cfg = ChainVecCfg(spin_rad_s=(0.0, 0.0), episode_seconds=1.0,
                      damping_ratio_range=((damping_ratio, damping_ratio) if damping_ratio
                                           else (1.0, 1.0)))
    env = ChainVecEnv(num_envs=1, cfg=cfg, seed=0, device="cpu")
    env.reset()
    # the step response must start from rest at zero: reset() randomises the initial joint angles
    # (u(-0.4, 0.4) yaw), which otherwise leaks into the "overshoot" and "rise time" numbers
    with torch.no_grad():
        env.yaw[:] = 0.0
        env.pitch[:] = 0.0
        env.yaw_rate[:] = 0.0
        env.pitch_rate[:] = 0.0
    if bandwidth_hz is not None:
        env.bandwidth_hz[:] = bandwidth_hz
        env.rate_max[:] = 3.0
    if damping_ratio is not None:
        env.damping_ratio[:] = damping_ratio
        env.refresh_loop_flags()          # the branch flags are cached at reset (see ChainVecEnv)
    target = torch.full((1,), step)
    zero = torch.zeros(1)
    times, yaw = [], []
    for k in range(int(round(seconds / dt))):
        env._close_loop(target, zero, dt)
        times.append((k + 1) * dt)
        yaw.append(float(env.yaw[0]))
    return {"t": times, "yaw": yaw}


def mujoco_step(step: float, seconds: float, dt: float = 0.001) -> dict:
    gimbal = MuJoCoGimbal()
    pid = GimbalPid.from_config(load_config("robot"))
    state = gimbal.state
    times, yaw = [], []
    for k in range(int(round(seconds / dt))):
        out = pid.step(step, 0.0, state["yaw"], state["pitch"], state["yaw_rate"],
                       state["pitch_rate"], dt)
        state = gimbal.step(out["yaw_torque"], out["pitch_torque"], dt)
        times.append((k + 1) * dt)
        yaw.append(float(state["yaw"]))
    return {"t": times, "yaw": yaw}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--step_rad", type=float, default=0.2)
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--dt", type=float, default=0.01)
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports"
                                         / "axis_response_compare.json"))
    args = ap.parse_args(argv)
    twin = twin_step(args.step_rad, args.seconds, args.dt)
    twin_slow = twin_step(args.step_rad, args.seconds, args.dt, bandwidth_hz=0.8)
    twin_fast = twin_step(args.step_rad, args.seconds, args.dt, bandwidth_hz=1.9)
    mj = mujoco_step(args.step_rad, args.seconds)
    # the oscillatory branch: how much of the real plant's overshoot can the twin's plant family
    # reach, i.e. is the shape axis wired rather than only the speed
    damped = {}
    for zeta in (0.9, 0.8, 0.7, 0.6, 0.5, 0.4):
        run = twin_step(args.step_rad, args.seconds, args.dt, bandwidth_hz=1.9, damping_ratio=zeta)
        damped[f"twin_zeta_{zeta:g}"] = metrics(np.array(run["t"]), np.array(run["yaw"]),
                                                args.step_rad)
    report = {
        "step_rad": args.step_rad,
        "twin": metrics(np.array(twin["t"]), np.array(twin["yaw"]), args.step_rad),
        "twin_bandwidth_0p8Hz": metrics(np.array(twin_slow["t"]), np.array(twin_slow["yaw"]),
                                        args.step_rad),
        "twin_bandwidth_1p9Hz": metrics(np.array(twin_fast["t"]), np.array(twin_fast["yaw"]),
                                        args.step_rad),
        "mujoco_rigid_pid": metrics(np.array(mj["t"]), np.array(mj["yaw"]), args.step_rad),
        "twin_damping_sweep": damped,
        "note": ("twin = measured closed-loop lag model; mujoco = the real two-loop PID against the "
                 "rigid plant.  The difference is what goal 21 asks to record, and it is why the "
                 "twin's dynamic DR is a bandwidth/rate/accel range rather than PID gains.  "
                 "twin_damping_sweep opens the same closed loop's second-order shape: zeta == 1 is "
                 "the historical first-order curve, and lower zeta trades damping for overshoot."),
    }
    out = Path(args.out)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    for name, row in report.items():
        if isinstance(row, dict) and "rise_time_90_s" in row:
            print(f"[axis] {name:22s} rise90={row['rise_time_90_s']:.3f}s "
                  f"settle98={row['settle_time_98_s']:.3f}s "
                  f"overshoot={row['overshoot_frac'] * 100:.1f}% "
                  f"final_err={row['final_error_rad']:+.4f} rad")
    print(f"[axis] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
