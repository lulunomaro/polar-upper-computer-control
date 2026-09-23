"""Diagnostic: does a constant torque actually move the gimbal joints in PhysX?

    python gimbal_lab/scripts/probe_gimbal_torque.py --steps 400

Prints the actuator bindings, the effort target buffer and the joint state, so a mis-bound
actuator (our PID output going nowhere) is obvious instead of looking like "the PID is broken".
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

THIS = Path(__file__).resolve()
ROOT = THIS.parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from isaaclab.app import AppLauncher  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("--steps", type=int, default=400)
parser.add_argument("--torque", type=float, default=0.5)
AppLauncher.add_app_launcher_args(parser)
args_cli, _ = parser.parse_known_args()
args_cli.headless = True
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import torch  # noqa: E402
import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import Articulation  # noqa: E402
from isaaclab.sim import SimulationCfg, SimulationContext  # noqa: E402

from gimbal_lab.assets.gimbal_asset import ensure_gimbal_usd, gimbal_articulation_cfg  # noqa: E402


def main() -> int:
    dt = 1.0 / 1000.0
    sim = SimulationContext(SimulationCfg(dt=dt, device="cuda:0"))
    light = sim_utils.DomeLightCfg(intensity=800.0)
    light.func("/World/Light", light)
    robot = Articulation(gimbal_articulation_cfg(ensure_gimbal_usd()))
    sim.reset()
    print("[probe] joint names:", robot.data.joint_names)
    for name, act in robot.actuators.items():
        print(f"[probe] actuator {name}: joints={act.joint_names} "
              f"stiffness={act.stiffness} damping={act.damping} "
              f"effort_limit={act.effort_limit}")
    yaw_idx, pitch_idx = robot.find_joints(["yaw", "pitch"])[0]
    try:
        print("[probe] is_fixed_base:", robot.is_fixed_base)
        print("[probe] actuators:", list(robot.actuators.keys()))
        print("[probe] physx view:", type(robot.root_physx_view).__name__)
        print("[probe] has set_dof_actuation_forces:",
              hasattr(robot.root_physx_view, "set_dof_actuation_forces"))
        props = robot.root_physx_view.get_dof_properties()
        print("[probe] dof props keys:", list(props.dtype.names) if props.dtype.names else props)
        for i, name in enumerate(robot.data.joint_names):
            row = props[i]
            print(f"[probe] dof {name}: {dict(zip(props.dtype.names, row))}")
    except Exception as exc:                     # noqa: BLE001
        print("[probe] dof properties unavailable:", exc)
    torque = torch.zeros((1, 2), device=sim.device)
    torque[0, 0] = args_cli.torque
    # measure the effective DOF inertia from two torque levels: acc = (tau - tau_f)/J
    from gimbal_lab.assets.gimbal_asset import apply_joint_torques

    for tau in (0.2, 0.5, 1.0):
        robot.reset()
        sim.step()
        robot.update(dt)
        samples = []
        for k in range(120):
            probe = torch.zeros((1, 2), device=sim.device)
            probe[0, 0] = tau
            apply_joint_torques(robot, probe, [yaw_idx, pitch_idx])
            sim.step()
            robot.update(dt)
            samples.append(float(robot.data.joint_acc[0][yaw_idx]))
        mean_acc = float(np.mean(samples[-30:]))
        print(f"[probe] torque={tau:.2f} N.m -> acc={mean_acc:.4f} rad/s^2 "
              f"(implied J={tau / mean_acc if mean_acc else float('nan'):.4f} kg.m^2)")

    # same measurement on the pitch axis (the sign of the joint axis is verified here too)
    for tau in (0.2, 0.5):
        robot.reset()
        sim.step()
        robot.update(dt)
        samples = []
        for k in range(120):
            probe = torch.zeros((1, 2), device=sim.device)
            probe[0, 1] = tau
            apply_joint_torques(robot, probe, [yaw_idx, pitch_idx])
            sim.step()
            robot.update(dt)
            samples.append(float(robot.data.joint_acc[0][pitch_idx]))
        mean_acc = float(np.mean(samples[-30:]))
        print(f"[probe] pitch torque={tau:.2f} N.m -> acc={mean_acc:+.4f} rad/s^2 "
              f"(implied J={tau / mean_acc if mean_acc else float('nan'):.4f} kg.m^2, "
              f"sign {'+' if mean_acc > 0 else '-'})")
    simulation_app.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
