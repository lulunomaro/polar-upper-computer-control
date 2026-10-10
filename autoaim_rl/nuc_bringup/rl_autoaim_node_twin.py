"""The twin line's robot node: tracker geometry in, ``SentryCommand`` out.

This is the thin ROS wrapper around ``deployment/autoaim_loop.py`` (the timing rules), 
``deployment/njust_frame.py`` (the geometry contract) and ``deployment/pnp_bridge.py`` (the actor).  Those
three are unit-tested off the robot; this file only moves messages, which is why it is ~150 lines and
has no policy or timing logic in it.  The Isaac line's NUC trial put its loop inline and paid for it: a
frozen measurement was chased across the map, and none of that could be checked before running it.

    python3 -B -u rl_autoaim_node_twin.py --onnx exports/actor.onnx

What it does *not* do, deliberately:

* it does not carry a detector -- the geometry comes from the tracker over
  ``topics.njust_geometry`` (see docs/AUTOAIM_NJUST_INTERFACE.md); that topic needs the
  ``register_output`` on the 南理 side before this node sees anything, and until then it publishes the
  held reference and never fires;
* it does not run in parallel with the traditional chain by accident: publishing ``/sentry/command``
  fights whoever else does.  Stop the other publisher first (the NUC README's warning), or run with
  ``--shadow``, which logs instead of publishing.

Safety conventions follow the existing node: observing a stop file latches publishing off until
restart (removing it does not resume), non-finite inputs hold, and
``gimbal_valid`` is only true while the loop is actually tracking.
"""

from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import sys
import time

import numpy as np

import rclpy                                                    # noqa: E402
from rclpy.node import Node                                    # noqa: E402
from rclpy.qos import qos_profile_sensor_data                  # noqa: E402
from sentry_msgs.msg import GimbalState, SentryCommand         # noqa: E402
from std_msgs.msg import Float64MultiArray                     # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "sim2real"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from common.config import load_config                                      # noqa: E402
from deployment.autoaim_loop import AutoAimLoop                            # noqa: E402
from deployment.njust_frame import parse_frame                             # noqa: E402
from deployment.pnp_bridge import PnpActorBridge, command_to_shadow_fields  # noqa: E402
from sim2real.autoaim_tuning import deployment_field_tuning                 # noqa: E402
from deployment.shadow_mode import ShadowLogger, ShadowRecord              # noqa: E402

STOP_FILE = "/tmp/rl_aa/stop"


def shadow_enabled(config: dict, requested: bool = False) -> bool:
    """Only an explicit YAML false permits publishing; CLI can only add shadow mode."""
    section = config.get("shadow_mode")
    configured = section.get("enabled") if isinstance(section, dict) else None
    return bool(requested) or configured is not False


class TwinAutoAimNode(Node):
    """Subscribe the tracker geometry and the gimbal state, publish the gimbal reference."""

    def __init__(self, onnx: str | Path, *, shadow: bool = False, stop_file: str = STOP_FILE,
                 config: dict | None = None, logger=None) -> None:
        super().__init__("rl_autoaim_twin")
        cfg = config if config is not None else load_config("deployment")
        topics, rates = cfg["topics"], cfg["rates_hz"]
        self.shadow = shadow_enabled(cfg, shadow)
        self.stop_file = stop_file
        self._publication_inhibited = False
        self.logger = logger
        regime = cfg.get("regime", {}) or {}
        gate = float(regime.get("static_gate_omega_rad_s", 0.0) or 0.0)
        # goal §30's field tuning: the same TuningFile the other line uses (hot-reloaded from the path
        # configs/deployment.yaml declares).  Until 2026-09-26 this node never read it, so the knobs a
        # range session adjusts were inert on the twin line.
        self.bridge = PnpActorBridge(onnx_path=onnx, tuning=deployment_field_tuning(),
                                     static_gate_omega=(gate if gate > 0.0 else None),
                                     gate_estimator=str(regime.get("gate_estimator", "naive")),
                                     gate_dwell_s=float(regime.get("gate_dwell_s", 0.0) or 0.0))
        self.loop = AutoAimLoop(self.bridge)
        self.traditional = (0.0, 0.0, False)          # yaw, pitch, fire from /sentry/autoaim_out
        self.frames = 0
        self.published = 0
        self.create_subscription(GimbalState, topics["gimbal_state"], self._on_gimbal,
                                 qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, topics["njust_geometry"], self._on_geometry, 10)
        if self.shadow:
            self.create_subscription(Float64MultiArray, topics["ros_autoaim_out"],
                                     self._on_traditional, 10)
        self.pub = self.create_publisher(SentryCommand, topics["command"], 10)
        period = 1.0 / float(rates["rl"])
        self.create_timer(period, self._tick)
        self.get_logger().info(f"twin auto-aim ready: geometry={topics['njust_geometry']} "
                               f"command={topics['command']} shadow={self.shadow} "
                               f"static_gate_omega={gate:g}")

    # -- inputs ---------------------------------------------------------------------------
    def _on_gimbal(self, msg: GimbalState) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        self.loop.on_gimbal(now, float(msg.yaw), float(msg.pitch), float(msg.yaw_velocity),
                            float(msg.pitch_velocity))

    def _on_geometry(self, msg: Float64MultiArray) -> None:
        try:
            frame = parse_frame(list(msg.data))
        except ValueError as exc:                     # malformed frame: hold, do not guess
            self.get_logger().warn(f"geometry frame rejected: {exc}")
            return
        if self.loop.on_frame(frame):
            self.frames += 1

    def _on_traditional(self, msg: Float64MultiArray) -> None:
        """``[dx, dy, dz, control, shoot]`` -- a direction, so the angles are its own atan2/asin."""

        if len(msg.data) < 5:
            return
        dx, dy, dz, control, shoot = (float(v) for v in msg.data[:5])
        self.traditional = (math.atan2(dy, dx), math.atan2(dz, math.hypot(dx, dy)),
                            bool(control > 0.5 and shoot > 0.5))

    # -- output --------------------------------------------------------------------------
    def _tick(self) -> None:
        if os.path.exists(self.stop_file):
            self._publication_inhibited = True
            self.loop.halt()
        if self._publication_inhibited:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        command = self.loop.tick(now)
        if self.shadow:
            self._log(now, command)
            return
        if not (math.isfinite(command.yaw_ref) and math.isfinite(command.pitch_ref)):
            return
        msg = SentryCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.gimbal_yaw = float(command.yaw_ref)
        msg.gimbal_pitch = float(command.pitch_ref)
        msg.gimbal_valid = bool(command.tracking)
        msg.tracking = bool(command.tracking)
        msg.fire = 1 if command.fire else 0
        msg.fric_on = bool(command.fire)
        msg.take_over = False
        self.pub.publish(msg)
        self.published += 1

    def _log(self, now: float, command) -> None:
        if self.logger is None:
            return
        # Telemetry belongs to this tick, not mutable bridge attributes or an older inference.
        actor_command = command.telemetry.get("shadow_command")
        if actor_command is not None:
            fields = command_to_shadow_fields(now, command.telemetry.get("shadow_sample"),
                                              actor_command, *self.traditional)
        else:
            # A hold has no actor observation/residual. Record missing values explicitly instead
            # of inventing a zero measurement or replaying the last tracking recommendation.
            missing = float("nan")
            fields = dict(t=now, pnp_x=missing, pnp_y=missing, pnp_z=missing,
                          pnp_armor_yaw=missing, pnp_confidence=0.0, pnp_age_s=missing,
                          traditional_yaw=self.traditional[0], traditional_pitch=self.traditional[1],
                          traditional_fire=self.traditional[2], rl_dx=missing, rl_dy=missing,
                          rl_dz=missing)
        # The log describes the loop's final limited/inhibited output, never the raw actor output.
        fields.update(rl_yaw=float(command.yaw_ref), rl_pitch=float(command.pitch_ref),
                      rl_fire=bool(command.fire))
        self.logger.log(ShadowRecord(**fields))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="twin-line RL auto-aim node (goal 25/26)")
    ap.add_argument("--onnx", default=str(ROOT / "exports" / "actor.onnx"))
    ap.add_argument("--shadow", action="store_true",
                    help="record instead of publishing: stage 1 (goal 27), no command fight")
    ap.add_argument("--shadow-log", default="/var/log/autoaim/shadow/twin.jsonl")
    ap.add_argument("--stop-file", default=STOP_FILE,
                    help="observing this file latches publishing off until restart; removing it does not resume")
    args = ap.parse_args(argv)
    rclpy.init()
    cfg = load_config("deployment")
    shadow = shadow_enabled(cfg, args.shadow)
    logger = ShadowLogger(args.shadow_log, flush_every=1) if shadow else None
    node = TwinAutoAimNode(args.onnx, shadow=shadow, stop_file=args.stop_file,
                           config=cfg, logger=logger)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if logger is not None:
            logger.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
