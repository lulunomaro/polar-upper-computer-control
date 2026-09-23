"""Diagnostic: constant-reference tracking error time series (is it a limit cycle or an offset?)."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

THIS = Path(__file__).resolve()
ROOT = THIS.parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from isaaclab.app import AppLauncher  # noqa: E402

import argparse  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("--steps", type=int, default=1500)
AppLauncher.add_app_launcher_args(parser)
args_cli, _ = parser.parse_known_args()
args_cli.headless = True
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import torch  # noqa: E402
import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import Articulation  # noqa: E402
from isaaclab.sim import SimulationCfg, SimulationContext  # noqa: E402

from common.config import load_config  # noqa: E402
from control.pid import GimbalPid  # noqa: E402
from gimbal_lab.assets.gimbal_asset import (  # noqa: E402
    apply_joint_torques, ensure_gimbal_usd, gimbal_articulation_cfg)


def main() -> int:
    dt = 1.0 / 1000.0
    sim = SimulationContext(SimulationCfg(dt=dt, device="cuda:0"))
    light = sim_utils.DomeLightCfg(intensity=800.0)
    light.func("/World/Light", light)
    robot = Articulation(gimbal_articulation_cfg(ensure_gimbal_usd()))
    sim.reset()
    yaw_idx, pitch_idx = robot.find_joints(["yaw", "pitch"])[0]
    cfg = load_config("robot")
    pid = GimbalPid.from_config(cfg)
    dyn = cfg["dynamics"]
    fr = torch.tensor([[dyn["friction_yaw_nm"], dyn["friction_pitch_nm"]]], device=sim.device)
    dp = torch.tensor([[dyn["viscous_damping_yaw_nm_s"],
                        dyn["viscous_damping_pitch_nm_s"]]], device=sim.device)
    ref = (0.10, 0.05)
    for k in range(args_cli.steps):
        pos = robot.data.joint_pos[0].detach()
        vel = robot.data.joint_vel[0].detach()
        out = pid.step(ref[0], ref[1], float(pos[yaw_idx]), float(pos[pitch_idx]),
                       float(vel[yaw_idx]), float(vel[pitch_idx]), dt)
        apply_joint_torques(robot,
                            torch.tensor([[out["yaw_torque"], out["pitch_torque"]]],
                                         device=sim.device), [yaw_idx, pitch_idx],
                            joint_velocities=vel[None, :], friction_nm=fr, damping_nm_s=dp)
        sim.step()
        robot.update(dt)
        if k % 50 == 0 and k >= args_cli.steps - 800:
            p = robot.data.joint_pos[0].detach().cpu().numpy()
            v = robot.data.joint_vel[0].detach().cpu().numpy()
            print(f"[cref] t={k * dt:6.3f} yaw_err={np.degrees(p[yaw_idx] - ref[0]):+7.3f}deg "
                  f"pitch_err={np.degrees(p[pitch_idx] - ref[1]):+7.3f}deg "
                  f"yaw_v={v[yaw_idx]:+7.4f} pitch_v={v[pitch_idx]:+7.4f} "
                  f"tau=({out['yaw_torque']:+.4f},{out['pitch_torque']:+.4f})")
    simulation_app.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
