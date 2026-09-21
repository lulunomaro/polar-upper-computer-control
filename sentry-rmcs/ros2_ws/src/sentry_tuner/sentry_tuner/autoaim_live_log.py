#!/usr/bin/env python3
"""自瞄闭环实测记录器：INIT -> 落闸等靶 -> 首次锁定自动 arm -> 100Hz 录制 -> 自动落闸。

为什么这么排（现场踩过的顺序问题）：
  * 遥控器没电时用 bench_no_rc + bench_sw_sc=1 进"上档=自瞄"；
  * 但 sw==1 且 initialized_==false 时控制器先跑 **MODE_INIT 回中**，
    回中必须出力，所以"不 arm 就进 AUTO_AIM"是等不到的；
  * 所以：先 arm 让 INIT 跑完 -> 立刻落闸 -> 在**完全不出力**的状态下等自瞄
    锁定（此时 ref_yaw 照样跟着靶走，但没有力矩，云台不会动）-> 真锁上了再 arm。

用法（NUC 容器内，需先 source /opt/sentry_ws/install/setup.bash）：
  python3 autoaim_live_log.py --confirm-bench --duration 25 --max-torque 0.8
  python3 autoaim_live_log.py --confirm-bench --no-arm       # INIT 后只观察不出力

输出：
  /tmp/autoaim_live.csv    100Hz 采样（含 wait/arm 两段，phase 列区分）
  /tmp/autoaim_live.txt    全过程文字日志 + 结束时统计
"""
import argparse
import csv
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sentry_msgs.msg import GimbalState
from std_msgs.msg import Float64MultiArray

from sentry_tuner.bench_common import set_param, wrap_pi

AUTO_AIM = 4          # GimbalState.MODE_AUTO_AIM
AIM_TRACKING = 1
DIR_MIN = 1e-6

FIELDS = ["t", "phase", "mode", "aim_mode", "out_active", "yaw", "pitch",
          "yaw_vel", "pitch_vel", "ref_yaw", "ref_pitch",
          "dx", "dy", "dz", "ctrl", "shoot", "err_ref_yaw", "err_ref_pitch"]


class Recorder(Node):
    def __init__(self, rate_hz):
        super().__init__("autoaim_live_rec")
        self.state = None
        self.out = None
        self.rows = []
        self.t0 = time.monotonic()
        self.phase = "init"
        self.create_subscription(GimbalState, "/sentry/gimbal/state",
                                 self.on_state, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, "/sentry/autoaim_out",
                                 self.on_out,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(1.0 / rate_hz, self.on_tick)

    def on_state(self, m):
        self.state = m

    def on_out(self, m):
        self.out = m.data

    def direction(self):
        d = self.out
        if d is None or len(d) < 5:
            return (float("nan"),) * 5
        return tuple(float(v) for v in d[:5])

    def locked(self):
        dx, dy, dz, ctrl, _ = self.direction()
        return (math.isfinite(ctrl) and ctrl > 0.5
                and all(math.isfinite(v) for v in (dx, dy, dz))
                and math.hypot(dx, dy) >= DIR_MIN)

    def on_tick(self):
        s = self.state
        if s is None:
            return
        dx, dy, dz, ctrl, shoot = self.direction()
        yaw, pitch = float(s.yaw), float(s.pitch)
        ref_yaw, ref_pitch = float(s.ref_yaw), float(s.ref_pitch)
        try:
            ey = wrap_pi(ref_yaw - yaw)
            ep = ref_pitch - pitch
        except ValueError:
            ey = ep = float("nan")
        self.rows.append([
            round(time.monotonic() - self.t0, 4), self.phase,
            int(s.mode), int(s.aim_mode), 1 if s.output_active else 0,
            round(yaw, 5), round(pitch, 5),
            round(float(s.yaw_velocity), 5), round(float(s.pitch_velocity), 5),
            round(ref_yaw, 5), round(ref_pitch, 5),
            round(dx, 4), round(dy, 4), round(dz, 4), round(ctrl, 3), round(shoot, 3),
            round(ey, 5), round(ep, 5),
        ])

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def wait_for(self, pred, timeout, label):
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            self.spin(0.02)
            if pred():
                return True
        raise TimeoutError(f"等待超时: {label}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=25.0, help="arm 后录制时长 [s]")
    # 默认就是 sentry.yaml 的交付值（这样台架测出来的就是上车后的真实表现）
    ap.add_argument("--max-torque", type=float, default=1.0)
    ap.add_argument("--yaw-vel-max", type=float, default=1.0, help="yaw 速度环输出上限 [N·m]（力矩！不是速度）")
    ap.add_argument("--yaw-angle-max", type=float, default=3.0, help="yaw 角度环输出上限 [rad/s]（这才是速度刀）")
    ap.add_argument("--pitch-vel-max", type=float, default=0.6, help="pitch 速度环输出上限 [rad/s]")
    ap.add_argument("--torque-slew", type=float, default=4.0, help="力矩变化率限制 [N·m/s]")
    ap.add_argument("--yaw-slew", type=float, default=6.0, help="参考 yaw 限速率 [rad/s]（yaml 交付值）")
    ap.add_argument("--pitch-slew", type=float, default=3.0, help="参考 pitch 限速率 [rad/s]（yaml 交付值）")
    ap.add_argument("--rate", type=float, default=100.0, help="CSV 采样率 [Hz]")
    ap.add_argument("--lock-timeout", type=float, default=180.0, help="等首次锁定 [s]")
    ap.add_argument("--no-arm", action="store_true", help="INIT 后只观察，不重新 arm")
    ap.add_argument("--arm-now", action="store_true",
                    help="INIT 后直接 arm（云台先抬平），不等锁定；用于连续复测")
    ap.add_argument("--confirm-bench", action="store_true")
    ap.add_argument("--csv", default="/tmp/autoaim_live.csv")
    ap.add_argument("--txt", default="/tmp/autoaim_live.txt")
    args = ap.parse_args()
    if not args.confirm_bench:
        raise SystemExit("refusing to command motors without --confirm-bench")

    rclpy.init()
    n = Recorder(args.rate)
    lines = []
    armed = False

    def log(msg):
        print(msg, flush=True)
        lines.append(msg)

    try:
        n.wait_for(lambda: n.state is not None, 60.0, "gimbal state")
        log(f">>> gimbal state 就绪: mode={int(n.state.mode)} out_active={n.state.output_active}")

        # 安全力矩上限（INIT 也会用这一套）
        set_param("max_gimbal_torque", args.max_torque)
        set_param("yaw_angle_max_out", args.yaw_angle_max)
        set_param("yaw_velocity_max_out", args.yaw_vel_max)
        set_param("pitch_velocity_max_out", args.pitch_vel_max)
        set_param("max_torque_slew_nm_s", args.torque_slew)
        set_param("aim_max_slew_rad_s", args.yaw_slew)
        set_param("aim_max_slew_pitch_rad_s", args.pitch_slew)
        log(f">>> 限幅: torque={args.max_torque}N·m yaw_angle_max={args.yaw_angle_max}rad/s yaw_v_max={args.yaw_vel_max}N·m "
            f"pitch_v_max={args.pitch_vel_max} slew_xy={args.torque_slew}/{args.yaw_slew}")
        # 台架旁路：遥控器没电，模拟 SC 上档
        set_param("bench_no_rc", True)
        set_param("bench_sw_sc", 1)

        log(f">>> !! 现在跑 INIT 回中（云台会动一下，力矩上限 {args.max_torque} N·m）")
        set_param("require_arm_cycle", False)
        set_param("enable_output", True)
        armed = True
        n.wait_for(lambda: int(n.state.mode) == AUTO_AIM, 60.0, "INIT -> MODE_AUTO_AIM")
        log(f">>> INIT 完成，已进入 MODE_AUTO_AIM（aim_mode={int(n.state.aim_mode)}）")

        if args.arm_now:
            log(">>> --arm-now：保持 arm（云台已抬平，等你把靶举进画面）")
        else:
            set_param("enable_output", False)
            armed = False
            n.spin(0.3)
            log(">>> 已落闸：现在云台不出力。可以放心把装甲板举到相机前")

        n.phase = "wait"
        n.wait_for(lambda: n.locked(), args.lock_timeout, "首次锁定")
        dx, dy, dz, ctrl, shoot = n.direction()
        log(f">>> 首次锁定！ctrl={ctrl:.0f} dir=({dx:+.3f},{dy:+.3f},{dz:+.3f})"
            f" state yaw={float(n.state.yaw):+.3f} ref={float(n.state.ref_yaw):+.3f}")
        log(">>> ref 应该稳稳跟着靶、不跳 2pi（修复前这里会出现 |ref| > 4 的越界值）")

        if args.no_arm:
            log(">>> --no-arm：继续不出力观察 10s 后退出")
            n.spin(10.0)
            raise SystemExit(0)

        set_param("enable_output", True)
        armed = True
        n.wait_for(lambda: n.state.output_active, 15.0, "output active")
        log(f">>> 已 arm（{args.max_torque} N·m），开始 {args.duration}s 录制")

        n.phase = "arm"
        t_start = time.monotonic()
        next_report = t_start + 2.0
        while rclpy.ok() and time.monotonic() - t_start < args.duration:
            n.spin(0.05)
            if time.monotonic() >= next_report:
                next_report += 2.0
                s = n.state
                log(f"    [录制 {(time.monotonic() - t_start):5.1f}s] "
                    f"aim_mode={int(s.aim_mode)} yaw={float(s.yaw):+.3f} ref={float(s.ref_yaw):+.3f}"
                    f" err={wrap_pi(float(s.ref_yaw) - float(s.yaw)):+.4f}"
                    f" yaw_v={float(s.yaw_velocity):+.3f} out={int(s.output_active)}")
    except TimeoutError as e:
        log(f"!! {e}")
    except SystemExit:
        pass
    finally:
        try:
            set_param("enable_output", False, quiet=True)
            log(">>> 已落闸 enable_output=false")
        except Exception as e:
            log(f"!! 落闸失败: {e}")
        for k, v in (("bench_sw_sc", -1), ("bench_no_rc", False), ("require_arm_cycle", True)):
            try:
                set_param(k, v, quiet=True)
            except Exception:
                pass
        armed = False

        with open(args.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(FIELDS)
            w.writerows(n.rows)

        arm_rows = [r for r in n.rows if r[1] == "arm"]
        trk = [r for r in arm_rows if r[3] == AIM_TRACKING and r[2] == AUTO_AIM]
        log("")
        log(f"[统计] 样本 arm={len(arm_rows)} 其中 TRACKING={len(trk)}"
            f" ({100.0 * len(trk) / max(1, len(arm_rows)):.1f}%)")
        if trk:
            ey = [abs(r[16]) for r in trk if math.isfinite(r[16])]
            ev = [abs(r[7]) for r in trk if math.isfinite(r[7])]
            if ey:
                log(f"[统计] 跟踪误差 |ref-yaw| max={max(ey):.4f} mean={sum(ey) / len(ey):.4f} rad")
            if ev:
                log(f"[统计] yaw 角速度 |v| max={max(ev):.3f} mean={sum(ev) / len(ev):.3f} rad/s")
            log(f"[统计] |ref_yaw| max={max(abs(r[9]) for r in trk):.3f} rad（云台侧限位 4.0）")
        seq = [r[3] for r in arm_rows]
        flips = sum(1 for a, b in zip(seq, seq[1:]) if a != b)
        log(f"[统计] arm 段内 aim_mode 跳变次数 = {flips}（修复前会反复跳）")
        log(f"[结论] 判据：跟踪误差 max<0.05rad 且 跳变<=2；CSV: {args.csv}")
        with open(args.txt, "w") as f:
            f.write("\n".join(lines) + "\n")
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()