#!/usr/bin/env python3
"""阶段① 假自瞄：不依赖相机/RMCS 依赖，直接发 /sentry/command 验证云台自瞄全链路。

验证点：
  * SC 上档 -> 控制器进入 MODE_AUTO_AIM（sw==1 才进自瞄，bench_no_rc 进不去）
  * tracking=true 时云台跟随上游给的 gimbal_yaw/gimbal_pitch
  * 上游长时间不发帧 / tracking=false 时退出跟踪（command_timeout_sec）
  * 参考角限速（aim_max_slew_*）与力矩限幅都生效、不出现卡顿/失控

安全：幅度受限、只慢扫、越界或误差过大立刻停发并落闸；finally 里 enable_output=false。
用法（NUC 容器内）：
  python3 autoaim_fake_test.py --confirm-bench [--duration 12] [--amp-yaw 0.3] [--amp-pitch 0.15]
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import GimbalState, RemoteControl, SentryCommand

from sentry_tuner.bench_common import CTRL, require_finite, set_param, wait_for, wrap_pi

AUTO_AIM = 4  # GimbalState.MODE_AUTO_AIM


class FakeAutoAim(Node):
    def __init__(self):
        super().__init__("autoaim_fake_test")
        self.state = None
        self.rc = None
        self.create_subscription(GimbalState, "/sentry/gimbal/state",
                                 lambda m: setattr(self, "state", m), qos_profile_sensor_data)
        self.create_subscription(RemoteControl, "/sentry/remote_control",
                                 lambda m: setattr(self, "rc", m), qos_profile_sensor_data)
        self.pub = self.create_publisher(SentryCommand, "/sentry/command", 10)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.005)

    def wait(self, pred, timeout, label):
        # ⚠️ bench_common.wait_for 必须传 spin 回调，否则它不 spin 节点 -> 永远收不到消息
        return wait_for(pred, timeout, label,
                        spin=lambda dt: rclpy.spin_once(self, timeout_sec=dt))

    def send(self, yaw, pitch, tracking=True, fire=0):
        m = SentryCommand()
        m.header.stamp = self.get_clock().now().to_msg()
        m.vx = m.vy = m.wz = 0.0
        m.gimbal_yaw = float(yaw)
        m.gimbal_pitch = float(pitch)
        m.gimbal_valid = True
        m.tracking = bool(tracking)
        m.fire = int(fire)
        m.fric_on = False
        m.take_over = False          # 只接管云台，不动底盘
        self.pub.publish(m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=12.0)
    ap.add_argument("--amp-yaw", type=float, default=0.30)
    ap.add_argument("--amp-pitch", type=float, default=0.15)
    ap.add_argument("--period", type=float, default=8.0, help="扫掠周期 [s]")
    ap.add_argument("--max-torque", type=float, default=1.0)
    ap.add_argument("--confirm-bench", action="store_true")
    ap.add_argument("--no-rc", action="store_true", help="台架：模拟 SC 上档（遥控器没电时用）")
    ap.add_argument("--bench-sc", type=int, default=1, help="模拟的 SC 档位（1=上档=自瞄）")
    args = ap.parse_args()
    if not args.confirm_bench:
        raise SystemExit("refusing to command motors without --confirm-bench")
    require_finite("--duration", args.duration, lo=2.0, hi=120.0)
    require_finite("--amp-yaw", args.amp_yaw, lo=0.02, hi=1.0)
    require_finite("--amp-pitch", args.amp_pitch, lo=0.02, hi=0.5)
    require_finite("--max-torque", args.max_torque, lo=0.05, hi=1.5)

    rclpy.init()
    node = FakeAutoAim()
    enabled = False
    try:
        node.wait(lambda: node.state is not None, 60.0, "gimbal state")
        node.wait(lambda: node.rc is not None, 10.0, "remote control")
        print(">>> 自瞄需要 SC 上档（sw==1）。请把 SC 拨到上档；当前: "
              f"online={node.rc.online} s0(SC)={node.rc.s[0]}", flush=True)
        if getattr(args, "no_rc", False):
            sc = int(getattr(args, "bench_sc", 1))
            print(f">>> 台架旁路：bench_no_rc=true + bench_sw_sc={sc}（模拟 SC 档位）", flush=True)
            set_param("bench_no_rc", True)
            set_param("bench_sw_sc", sc)
        else:
            node.wait(lambda: node.rc.online and node.rc.s[0] == 1, 120.0, "RC online + SC 上档")
        print(">>> SC 上档已确认，等待云台节点就绪并进入 AUTO_AIM…", flush=True)

        set_param("max_gimbal_torque", args.max_torque)
        set_param("yaw_velocity_max_out", args.max_torque)
        set_param("pitch_velocity_max_out", min(args.max_torque, 0.6))
        set_param("max_torque_slew_nm_s", 2.0)
        set_param("require_arm_cycle", False)
        set_param("enable_output", True)
        enabled = True
        node.wait(lambda: node.state is not None and node.state.output_active, 15.0, "output active")
        node.wait(lambda: node.state is not None and node.state.mode == AUTO_AIM, 10.0, "AUTO_AIM 模式")
        print(">>> 已进入 MODE_AUTO_AIM，开始慢扫（跟踪误差应为小量）", flush=True)

        y0, p0 = float(node.state.yaw), float(node.state.pitch)
        rows, t0 = [], time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < args.duration:
            t = time.monotonic() - t0
            cy = y0 + args.amp_yaw * math.sin(2 * math.pi * t / args.period)
            cp = p0 + args.amp_pitch * math.sin(2 * math.pi * t / (args.period * 0.7))
            cp = max(min(cp, 0.20), -0.60)          # 留在机械行程内（控制坐标）
            node.send(cy, cp)
            node.spin(0.02)
            s = node.state
            if s is None:
                continue
            rows.append((t, cy, cp, float(s.yaw), float(s.pitch), int(s.mode),
                         1 if s.output_active else 0))
            if abs(wrap_pi(float(s.yaw) - cy)) > 0.6 or abs(float(s.pitch) - cp) > 0.5:
                print("!! 跟踪误差过大，停止发帧", flush=True)
                break
        # 刻意停发 1 秒，验证上游超时后退出跟踪（安全门）
        print(">>> 停发 1 秒，验证上游超时安全门…", flush=True)
        node.spin(1.0)
        # 丢目标后**大模式仍然是 AUTO_AIM(4)**，只是子模式切到 SEARCHING(0) —— 要看 aim_mode
        node.send(y0, p0)
        node.spin(0.5)

        n = len(rows)
        ey = [abs(wrap_pi(r[3] - r[1])) for r in rows]
        ep = [abs(r[4] - r[2]) for r in rows]
        auto_n = sum(1 for r in rows if r[5] == AUTO_AIM)
        act_n = sum(1 for r in rows if r[6] == 1)
        print(f"[result] samples={n} mode_AUTO_AIM={auto_n}/{n} output_active={act_n}/{n}", flush=True)
        if n:
            print(f"[result] yaw  |err| max={max(ey):.4f} mean={sum(ey)/n:.4f} rad", flush=True)
            print(f"[result] pitch|err| max={max(ep):.4f} mean={sum(ep)/n:.4f} rad", flush=True)
        timed_out_aim = int(node.state.aim_mode) if node.state else -1
              flush=True)
        print(f"[result] 停发 1s 后 aim_mode={timed_out_aim}（0=SEARCHING 即已退出跟踪；1=还在 TRACKING 才是 bug）", flush=True)\n        ok = (n > 0 and auto_n > n * 0.8 and act_n > n * 0.8 and timed_out_aim != 1 and max(ep) < 0.15)
        print(f"[verdict] autoaim_link_ok={ok}", flush=True)
    finally:
        try:
            node.send(0.0, 0.0, tracking=False)
        except Exception:
            pass
        if enabled:
            try:
                set_param("enable_output", False)
            except Exception as e:
                print(f"[warn] disable output failed: {e}", flush=True)
        for k, v in (("bench_sw_sc", -1), ("bench_no_rc", False), ("require_arm_cycle", True)):
            try:
                set_param(k, v)
            except Exception:
                pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
