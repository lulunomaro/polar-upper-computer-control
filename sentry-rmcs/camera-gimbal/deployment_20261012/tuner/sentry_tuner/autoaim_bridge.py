#!/usr/bin/env python3
"""哨兵自瞄桥（我们这侧）：RMCS 自瞄 <-> /sentry/command

1) /sentry/attitude  ->  /sentry/imu_raw  [qx,qy,qz,qw,gx,gy,gz]
   （喂给 RMCS 自瞄的 ImuSnapshot，姿态约定要与它的 OdomImu 对齐；
     用 --yaw-offset/--pitch-offset/--roll-offset 和 --axis-map 现场标定）
2) /sentry/autoaim_out [dx,dy,dz,control,shoot] -> /sentry/command (SentryCommand)

   ⚠️ 坐标契约（详见 docs/AUTO_AIM_INTEGRATION.md，实测确认，不要翻）：
     * 自瞄给的是**世界绝对方向** (dx,dy,dz)；
     * 我们 /sentry/command 的 gimbal_yaw/gimbal_pitch 是
       "启动锁存零位之后的**相对角**"，符号与 IMU 一致（pitch 正 = 低头）；
     * 所以必须走**相对增量**，不能把世界绝对角直接发下去：
         cmd_yaw   = wrap(state.yaw + wrap(yaw_world - att.yaw))
         cmd_pitch = state.pitch - (elev + att.pitch)      # elev = atan2(dz,horiz)

   ⚠️ RMCS 侧"没有目标"的约定（2026-09-22 实机抓到）：
         data = [nan, nan, nan, 0.0, 0.0]
     即**方向用 NaN + control=0** 表示"没锁定"。桥必须把这一帧翻译成
     tracking=false 下发给云台（让它按自己的 SEARCHING 逻辑走），
     不能因为"数值非有限"就整帧丢掉：桥一旦静默，云台侧
     command_timeout_sec(0.3s) 超时 -> kStale -> 同样进 SEARCH，
     但状态不可控、日志也看不出来。宁可显式发。

   安全处理（每一条都对应一次实车事故）：
     a) cmd_yaw 必须 wrap 到 [-pi,pi]。state.yaw 最坏情况贴 ±pi，加上 dyaw
        会跑到 ±2pi；而云台侧 TargetGate 有 aim_yaw_limit_rad（默认 4.0）
        范围检查，超了直接判 kOutOfRange -> 退回 SEARCH 扫掠，表现就是
        "锁着锁着突然大幅甩出去、目标全丢"。
     b) cmd_pitch 同样限幅到 TargetGate 的 aim_pitch_limit_rad（默认 1.40）。
        靶子高度差大时 elev 会把 pitch 推出去，同样触发 kOutOfRange。
     c) 持续跟踪期间单帧 yaw 跳变 > --glitch-jump 判为脏帧：保持上一帧命令
        继续发（重打时间戳，避免云台侧超时退搜索），超过 --glitch-hold-sec
        秒才承认是真的跳变。
     d) control=0 后先维持 tracking=true --loss-hold-sec 秒（默认 0.30），
        短暂漏检不再立刻退 SEARCH —— 2026-09-22 实测：上游一次丢帧中位数
        0.69s，若立刻退搜索，云台会在 1s 后开始 ±0.9rad 扫掠、直接跑离目标
        （这就是"丢靶后大幅转动云台、完全丢目标"的最后一段机制）。
     ⚠️ 这两个阈值必须按**时间**：/sentry/autoaim_out 是 RMCS executor 心跳
        （实测 ~2000 Hz），不是相机帧率，按帧数等于没有迟滞。
     e) 锁定状态给脏方向(NaN) -> 整帧丢弃，绝不按 0 方向转正前方。

   状态机本体是 CommandFilter，帧分类是 classify_frame（都不碰 ROS），
   单测见 test/test_autoaim_bridge_math.py。
"""
import argparse
import math
import time
from collections import deque

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.parameter import Parameter
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sentry_msgs.msg import Attitude, GimbalState, RefereeStatus, SentryCommand
from std_msgs.msg import Float64MultiArray, Int32

from sentry_tuner import ballistic_adjust

TWO_PI = 2.0 * math.pi

# 云台侧 TargetGate 的默认范围（rad）。留余量，保证一定过 gate。
DEFAULT_YAW_LIMIT = math.pi          # gate 默认 4.0 -> wrap 之后必然通过
DEFAULT_PITCH_LIMIT = 1.30           # gate 默认 1.40

# 方向向量退化阈值（水平分量），小于它 atan2 没有意义
MIN_HORIZ = 1e-6

# Read-only diagnostics; these codes are not consumed by the controller.
DIAGNOSTIC_STATE = {"search": 0, "accept": 1, "hold_loss": 2,
                    "hold_glitch": 3, "hold_reacq": 4, "bad_frame": 5,
                    "stale_feedback": 6}


def wrap_pi(angle):
    """把角度规整到 [-pi, pi]。非有限值原样返回，由调用方判定丢弃。"""
    if not math.isfinite(angle):
        return angle
    return math.atan2(math.sin(angle), math.cos(angle))


def classify_frame(dx, dy, dz, control, shoot):
    """把一帧 /sentry/autoaim_out 分类成 'track' / 'search' / 'drop'。

    纯函数，可单元测试 —— 这是最容易写出致命 bug 的地方：
      * 锁定 + 有效方向           -> track
      * 未锁定 + 有效方向         -> search（方向仍然算出来，交给重捕迟滞）
      * 未锁定 + NaN/退化方向     -> search（RMCS 的"无目标"约定）
      * 锁定 + NaN/退化方向       -> drop（脏帧，绝不按 0 方向转会正前方）
      * control/shoot 本身非有限 -> drop
    """
    if not (math.isfinite(control) and math.isfinite(shoot)):
        return "drop"
    tracking_req = control > 0.5
    dir_ok = (all(math.isfinite(v) for v in (dx, dy, dz))
              and math.hypot(dx, dy) >= MIN_HORIZ)
    if dir_ok:
        return "track" if tracking_req else "search"
    return "drop" if tracking_req else "search"


def compute_target(state_yaw, state_pitch, att_yaw, att_pitch, dx, dy, dz,
                   yaw_sign=1.0, yaw_offset=0.0, pitch_sign=1.0, pitch_offset=0.0):
    """自瞄世界方向 -> 云台控制坐标下的相对角命令（纯函数，可单测）。

    返回 (cmd_yaw, cmd_pitch, yaw_world, elev)，单位 rad。
    """
    yaw_world = math.atan2(dy, dx)
    dyaw = wrap_pi(yaw_world - att_yaw)
    cmd_yaw = wrap_pi(state_yaw + dyaw * yaw_sign + yaw_offset)
    horiz = math.hypot(dx, dy)
    elev = math.atan2(dz, horiz)
    cmd_pitch = state_pitch - (elev + att_pitch) * pitch_sign + pitch_offset
    return cmd_yaw, cmd_pitch, yaw_world, elev


class CommandFilter:
    """跟踪状态机：脏帧保持 / 丢帧迟滞。纯逻辑，不碰 ROS。

    ⚠️ 阈值必须按**时间**而不是按帧数：RMCS 的 /sentry/autoaim_out 是
    executor 心跳（实测 ~2000 Hz），不是相机帧率（24 fps）。按帧数就等于
    没有迟滞 —— "丢 3 帧" 在 2000 Hz 下只有 1.5 ms。

    update() 返回 (yaw, pitch, tracking, fire, kind)，
    kind ∈ {"accept", "hold_glitch", "hold_loss", "search"}。
    """

    def __init__(self, glitch_jump=1.2, glitch_hold_sec=0.25, loss_hold_sec=0.30,
                 reacq_jump=1.2, reacq_confirm_sec=0.25, reacq_max_hold_sec=1.0,
                 clock=time.monotonic, reacq_near_jump=0.35, reacq_near_confirm_sec=0.08,
                 loss_coast_sec=0.15, loss_coast_rate=1.2):
        if not math.isfinite(glitch_jump) or glitch_jump <= 0.0:
            raise ValueError("glitch_jump must be a finite positive number")
        for name, v in (("glitch_hold_sec", glitch_hold_sec), ("loss_hold_sec", loss_hold_sec),
                        ("reacq_jump", reacq_jump), ("reacq_confirm_sec", reacq_confirm_sec),
                        ("reacq_max_hold_sec", reacq_max_hold_sec),
                        ("reacq_near_jump", reacq_near_jump),
                        ("reacq_near_confirm_sec", reacq_near_confirm_sec),
                        ("loss_coast_sec", loss_coast_sec),
                        ("loss_coast_rate", loss_coast_rate)):
            if not math.isfinite(v) or v < 0.0:
                raise ValueError(f"{name} must be a finite non-negative number")
        self.glitch_jump = float(glitch_jump)
        self.glitch_hold_sec = float(glitch_hold_sec)
        self.loss_hold_sec = float(loss_hold_sec)
        self.reacq_jump = float(reacq_jump)
        self.reacq_confirm_sec = float(reacq_confirm_sec)
        self.reacq_max_hold_sec = float(reacq_max_hold_sec)
        self.reacq_near_jump = float(reacq_near_jump)
        self.reacq_near_confirm_sec = min(float(reacq_near_confirm_sec), self.reacq_confirm_sec)
        self.loss_coast_sec = min(float(loss_coast_sec), self.loss_hold_sec)
        self.loss_coast_rate = float(loss_coast_rate)
        self.clock = clock
        self.reset()

    def reset(self):
        self.last_track = None      # (yaw, pitch, fire) —— 最近一帧真正采纳的命令
        self.glitch_since = None
        self.loss_since = None
        self.reacq_since = None     # 可疑重捕"方向未变"的起始时间
        self.reacq_yaw = None       # 可疑重捕的方向（用于判断是否同一个新目标）
        self.reacq_hard_since = None  # 进入保持的绝对起点（不随方向变化重置 -> 有界）
        self.reacq_near_since = None
        self.reacq_near_point = None
        self.fire_confirm_until = 0.0
        self.track_history = deque(maxlen=32)  # accepted (monotonic time, yaw)
        self.loss_rate = 0.0

    def _recent_yaw_rate(self):
        """Estimate the recent accepted yaw trend over 120 ms."""
        if len(self.track_history) < 4:
            return 0.0
        end = self.track_history[-1][0]
        hist = [(t, y) for t, y in self.track_history if end - t <= 0.12]
        if len(hist) < 4 or hist[-1][0] - hist[0][0] < 0.05:
            return 0.0
        vals = [hist[0][1]]
        for _, yaw in hist[1:]:
            vals.append(vals[-1] + wrap_pi(yaw - vals[-1]))
        tbar = sum(t for t, _ in hist) / len(hist)
        ybar = sum(vals) / len(vals)
        den = sum((t - tbar) ** 2 for t, _ in hist)
        if den <= 1e-9:
            return 0.0
        slope = sum((t - tbar) * (y - ybar) for (t, _), y in zip(hist, vals)) / den
        return max(-self.loss_coast_rate, min(self.loss_coast_rate, slope))

    def update(self, cmd_yaw, cmd_pitch, control, fire, now=None,
               actual_yaw=None, actual_pitch=None):
        now = self.clock() if now is None else now

        if not control:
            if now < self.fire_confirm_until:
                self.fire_confirm_until = now + self.reacq_confirm_sec
            self.glitch_since = None
            self.reacq_since = None
            self.reacq_yaw = None
            self.reacq_hard_since = None
            self.reacq_near_since = None
            self.reacq_near_point = None
            if self.last_track is not None:
                if self.loss_since is None:
                    self.loss_since = now
                    self.loss_rate = self._recent_yaw_rate()
                # 短暂丢帧（相机单帧漏检 / 换靶瞬间）先原地保持，
                # 别一丢就进 SEARCH —— 云台一进 SEARCH 就开始扫掠，会自己跑掉。
                if now - self.loss_since < self.loss_hold_sec:
                    y, p, _f = self.last_track
                    # 横向运动中停在丢检前的旧角度，会让板继续跑出画面。
                    # 只沿丢检前的已采纳方向短时滑行，最多 loss_coast_sec，
                    # 且绝不沿用开火指令。超时后由原有 SEARCH 接管。
                    coast = min(now - self.loss_since, self.loss_coast_sec)
                    y = wrap_pi(y + self.loss_rate * coast)
                    # ⚠️ fire 清 0：这一帧没有新目标，只是"短暂保持"，
                    #    沿用旧 fire 会在 require_tracking_to_fire 门后继续开火
                    #    （2026-09-22 仿真 s4 判定为安全问题）。
                    return y, p, True, 0, "hold_loss"
            self.last_track = None
            self.loss_since = None
            self.track_history.clear()
            self.loss_rate = 0.0
            return cmd_yaw, cmd_pitch, False, 0, "search"

        self.loss_since = None

        # ---- 重捕确认（"突然转 90 度"的根治）----
        # 2026-09-22 实测：丢靶后自瞄会偶尔报一个偏 150°+ 的假方向
        # （detector 锁到别的红色物体 / 预测器漂移），只持续 0.1~0.2s。
        # 从"丢靶状态"恢复时，如果新方向离云台**当前实际指向**很远，
        # 就先原地保持，必须连续 reacq_confirm_sec 秒都指向同一个新方向才跟随。
        if self.last_track is None and actual_yaw is not None:
            d = wrap_pi(cmd_yaw - actual_yaw)
            # 视野附近的小误差也要确认，但不应与远处可疑方向一样冻结 250ms。
            # 连续 80ms 且 yaw/pitch 均邻近时允许开始跟随；开火仍等满原确认窗。
            if math.isfinite(d):
                same = (self.reacq_yaw is not None
                        and abs(wrap_pi(cmd_yaw - self.reacq_yaw)) <= self.reacq_jump)
                if not same:
                    self.reacq_since = now
                    self.reacq_yaw = cmd_yaw
                if self.reacq_hard_since is None:
                    self.reacq_hard_since = now
                held_hard = now - self.reacq_hard_since
                held_same = 0.0 if self.reacq_since is None else now - self.reacq_since
                near = (actual_pitch is not None and math.isfinite(actual_pitch)
                        and math.isfinite(cmd_pitch) and abs(d) <= self.reacq_near_jump
                        and abs(cmd_pitch - actual_pitch) <= self.reacq_near_jump)
                if near:
                    previous = self.reacq_near_point
                    if (previous is None
                            or abs(wrap_pi(cmd_yaw - previous[0])) > self.reacq_near_jump / 2
                            or abs(cmd_pitch - previous[1]) > self.reacq_near_jump / 2):
                        self.reacq_near_since = now
                        self.reacq_near_point = (cmd_yaw, cmd_pitch)
                else:
                    self.reacq_near_since = None
                    self.reacq_near_point = None
                near_ready = (self.reacq_near_since is not None
                              and now - self.reacq_near_since >= self.reacq_near_confirm_sec)
                # 保持条件：方向还没连续稳定 reacq_confirm_sec（且没超过硬上界）。
                #   * 一两帧的假目标/瞟一眼 -> 一直保持，云台不动（不甩头）
                #   * 真目标 -> 连续稳定 confirm_sec(0.25s) 后放行
                #   * 方向一直乱变 -> 硬上界 reacq_max_hold_sec(1.0s) 后强制放行（防卡死）
                if (not near_ready and held_same < self.reacq_confirm_sec
                        and held_hard < self.reacq_max_hold_sec):
                    hold_y = actual_yaw
                    hold_p = actual_pitch if actual_pitch is not None else cmd_pitch
                    if math.isfinite(hold_y):
                        # fire 清 0：这一帧并没有对准新目标
                        return float(hold_y), float(hold_p), True, 0, "hold_reacq"
                if near_ready and held_same < self.reacq_confirm_sec:
                    self.fire_confirm_until = now + self.reacq_confirm_sec - held_same
        self.reacq_since = None
        self.reacq_yaw = None
        self.reacq_hard_since = None
        self.reacq_near_since = None
        self.reacq_near_point = None

        if self.last_track is not None:
            jump = wrap_pi(cmd_yaw - self.last_track[0])
            if math.isfinite(jump) and abs(jump) > self.glitch_jump:
                if self.glitch_since is None:
                    self.glitch_since = now
                if now - self.glitch_since < self.glitch_hold_sec:
                    y, p, _f = self.last_track
                    return y, p, True, 0, "hold_glitch"
            else:
                self.glitch_since = None

        self.glitch_since = None
        if now < self.fire_confirm_until:
            fire = 0
        if self.last_track is not None and abs(wrap_pi(cmd_yaw - self.last_track[0])) > 0.35:
            self.track_history.clear()  # reacquisition jump is not a velocity sample
        self.track_history.append((now, cmd_yaw))
        self.loss_rate = 0.0
        self.last_track = (cmd_yaw, cmd_pitch, fire)
        return cmd_yaw, cmd_pitch, True, fire, "accept"


def euler_to_quat(yaw, pitch, roll):
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    return (sr * cp * cy - cr * sp * sy,   # x
            cr * sp * cy + sr * cp * sy,   # y
            cr * cp * sy - sr * sp * cy,   # z
            cr * cp * cy + sr * sp * sy)   # w


class Bridge(Node):
    def __init__(self, args):
        super().__init__("autoaim_bridge")
        self.a = args
        self.adjustment = ballistic_adjust.load()
        self.declare_parameter("ballistic_yaw_deg", self.adjustment.yaw_deg)
        self.declare_parameter("ballistic_pitch_deg", self.adjustment.pitch_deg)
        self.declare_parameter("tracking_mode", self.adjustment.mode)
        self._syncing_adjustment = False
        self._adjustment_mtime = self._adjustment_file_mtime()
        self.add_on_set_parameters_callback(self._on_adjustment_parameters)
        self.create_timer(0.25, self._reload_adjustment)
        self.att = None
        self.state = None
        self.att_t = None
        self.state_t = None
        self.feedback_timeout = getattr(args, "feedback_timeout_sec", 0.30)
        self.ff_timeout = getattr(args, "ff_timeout_sec", 0.30)
        for name, value in (("feedback_timeout_sec", self.feedback_timeout),
                            ("ff_timeout_sec", self.ff_timeout)):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        self.last_cmd = None
        self.last_cmd_t = 0.0
        self.filt = CommandFilter(args.glitch_jump, args.glitch_hold_sec,
                                  args.loss_hold_sec, args.reacq_jump,
                                  args.reacq_confirm_sec, args.reacq_max_hold_sec,
                                  reacq_near_jump=getattr(args, "reacq_near_jump", 0.35),
                                  reacq_near_confirm_sec=getattr(args, "reacq_near_confirm_sec", 0.08),
                                  loss_coast_sec=getattr(args, "loss_coast_sec", 0.15),
                                  loss_coast_rate=getattr(args, "loss_coast_rate", 1.2))
        self.n_frames = 0
        self.n_glitch = 0
        self.n_loss_hold = 0
        self.n_clamps = 0
        self.n_bad = 0
        self.n_search = 0
        # ---- 前馈（reference 速度）----
        # 上游 /auto_aim/ff_v 只在大符路径计算（rune.cpp:102），装甲板路径恒为 0，
        # 所以前馈只能自己算：对参考角做**窗口线性回归**（不是相邻帧差分 ——
        # 相机 40fps 下相邻差分会变成"0 与大值交替"的方波，实测会把检测抖动
        # 放大成云台摆动），斜率再经一阶低通。
        self.ff_v = None
        self.ff_v_t = None
        self.ff_active = False
        self.ff_dir = None
        self.ff_hist = deque(maxlen=128)   # (t, cmd_yaw, cmd_pitch)
        self.ff_lp_yaw = 0.0
        self.ff_lp_pitch = 0.0
        self.ff_lp_t = 0.0
        self.n_reacq_hold = 0

        self.create_subscription(Attitude, "/sentry/attitude", self.on_att, qos_profile_sensor_data)
        self.create_subscription(GimbalState, "/sentry/gimbal/state", self.on_state, qos_profile_sensor_data)
        # ⚠️ 适配组件用 best_effort 发；RELIABLE 订阅会静默收不到
        self.create_subscription(Float64MultiArray, "/sentry/autoaim_out", self.on_cmd,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.imu_pub = self.create_publisher(Float64MultiArray, "/sentry/imu_raw",
                                             QoSProfile(depth=10))
        self.ff_pub = self.create_publisher(Float64MultiArray, "/sentry/aim_ff",
                                            QoSProfile(depth=10))
        self.create_subscription(Float64MultiArray, "/sentry/autoaim_ff_v", self.on_ff,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(0.01, self.publish_ff)      # 100Hz：上游 ff_v / 回归估计都是慢变量
        # 裁判系统机器人 ID 转发给 RMCS 自瞄（它用 /referee/id 判敌我颜色）。
        # 没接这个之前我们只能开 dangerous_fallback（RMCS 源码注明"严禁比赛时启用"），
        # 会把身份强行绑成红方、导致锁到错误目标（2026-09-22 实测假方向偏 150°+）。
        self.referee_id_pub = self.create_publisher(Int32, "/sentry/referee_id",
                                                    QoSProfile(depth=10))
        self.create_subscription(RefereeStatus, "/sentry/referee/status",
                                 self.on_referee, qos_profile_sensor_data)
        self.last_ref_id = None
        # BEST_EFFORT 发布要求订阅端也使用 BEST_EFFORT。
        self.cmd_pub = self.create_publisher(SentryCommand, "/sentry/command",
                                             QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.diagnostic_pub = self.create_publisher(
            Float64MultiArray, "/sentry/autoaim_bridge_diagnostics",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.get_logger().info(
            f"autoaim_bridge 就绪: yaw_sign={args.yaw_sign} yaw_offset={args.yaw_offset} "
            f"pitch_sign={args.pitch_sign} pitch_offset={args.pitch_offset} "
            f"ballistic=({self.adjustment.yaw_deg:+.2f},{self.adjustment.pitch_deg:+.2f})deg "
            f"tracking_mode={self.adjustment.mode} "
            f"yaw_limit={args.yaw_limit:.3f} pitch_limit={args.pitch_limit:.3f} "
            f"glitch_jump={args.glitch_jump} glitch_hold_sec={args.glitch_hold_sec} "
            f"loss_hold_sec={args.loss_hold_sec} loss_coast_sec={args.loss_coast_sec} "
            f"loss_coast_rate={args.loss_coast_rate} reacq_jump={args.reacq_jump} "
            f"reacq_confirm_sec={args.reacq_confirm_sec} reacq_max_hold_sec={args.reacq_max_hold_sec}")

    @staticmethod
    def _adjustment_file_mtime():
        try:
            return ballistic_adjust.DEFAULT_PATH.stat().st_mtime_ns
        except FileNotFoundError:
            return None

    def _on_adjustment_parameters(self, params):
        if self._syncing_adjustment:
            return SetParametersResult(successful=True)
        values = {"ballistic_yaw_deg": self.adjustment.yaw_deg,
                  "ballistic_pitch_deg": self.adjustment.pitch_deg,
                  "tracking_mode": self.adjustment.mode}
        for param in params:
            if param.name in values:
                values[param.name] = param.value
        try:
            updated = ballistic_adjust.Adjustment(
                values["ballistic_yaw_deg"], values["ballistic_pitch_deg"],
                values["tracking_mode"]).validated()
            ballistic_adjust.save(updated)
        except (OSError, ValueError, TypeError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        if updated != self.adjustment:
            self.adjustment = updated
            self.filt.reset()
            self.clear_ff()
        self._adjustment_mtime = self._adjustment_file_mtime()
        return SetParametersResult(successful=True)

    def _reload_adjustment(self):
        mtime = self._adjustment_file_mtime()
        if mtime is None or mtime == self._adjustment_mtime:
            return
        try:
            updated = ballistic_adjust.load()
        except (OSError, ValueError, TypeError) as exc:
            self.get_logger().error(f"命中点配置无效，保留上次有效值: {exc}")
            self._adjustment_mtime = mtime
            return
        self._adjustment_mtime = mtime
        if updated == self.adjustment:
            return
        self.adjustment = updated
        self.filt.reset()
        self.clear_ff()
        self._syncing_adjustment = True
        try:
            self.set_parameters([
                Parameter("ballistic_yaw_deg", value=updated.yaw_deg),
                Parameter("ballistic_pitch_deg", value=updated.pitch_deg),
                Parameter("tracking_mode", value=updated.mode),
            ])
        finally:
            self._syncing_adjustment = False

    def apply_adjustment(self, yaw, pitch):
        return ballistic_adjust.apply(yaw, pitch, self.adjustment)

    def on_state(self, m):
        if not all(math.isfinite(v) for v in (m.yaw, m.pitch)):
            self.state = None
            self.state_t = None
            self.clear_ff()
            return
        self.state = m
        self.state_t = time.monotonic()

    def feedback_fresh(self, now):
        return (self.att is not None and self.state is not None
                and all(t is not None and 0.0 <= now - t <= self.feedback_timeout
                        for t in (self.att_t, self.state_t)))

    def clear_ff(self):
        self.ff_active = False
        self.ff_dir = None
        self.ff_hist.clear()
        self.ff_lp_yaw = self.ff_lp_pitch = 0.0
        self.ff_lp_t = 0.0

    def on_ff(self, m):
        """上游视线角速度（当前只对大符非零）。"""
        if len(m.data) >= 3 and all(math.isfinite(v) for v in m.data[:3]):
            self.ff_v = (float(m.data[0]), float(m.data[1]), float(m.data[2]))
            self.ff_v_t = time.monotonic()
        else:
            self.ff_v = None
            self.ff_v_t = None

    @staticmethod
    def _slope(hist, idx):
        """hist=[(t,yaw,pitch)]，对第 idx 列做最小二乘斜率 [rad/s]（yaw 先解包）。"""
        n = len(hist)
        if n < 3:
            return 0.0
        tbar = sum(h[0] for h in hist) / n
        if idx == 1:
            vals, acc, prev = [], None, None
            for h in hist:
                v = h[1]
                acc = v if acc is None else acc + wrap_pi(v - prev)
                prev = v
                vals.append(acc)
        else:
            vals = [h[2] for h in hist]
        vbar = sum(vals) / n
        num = sum((h[0] - tbar) * (v - vbar) for h, v in zip(hist, vals))
        den = sum((h[0] - tbar) ** 2 for h in hist)
        return num / den if den > 1e-9 else 0.0

    def publish_ff(self):
        """把前馈角速度发给控制器（不跟踪时发 0，避免残留前馈）。

        优先用上游 ff_v（世界系视线角速度 ω=d×ḋ，见 rune.cpp:102）：
          ẏaw = ω_z / cos²(elev)；ėlev = ω_x·sin(yaw) − ω_y·cos(yaw)；pitch 取负（我们正=低头）
        上游为 0 时（装甲板永远如此）退回桥侧回归估计。
        """
        out = Float64MultiArray()
        vals = (0.0, 0.0)
        upstream_used = False
        now = time.monotonic()
        if (not self.feedback_fresh(now)
                or not 0.0 <= now - self.last_cmd_t <= self.ff_timeout):
            self.clear_ff()

        if self.ff_active and self.ff_v is not None and self.ff_dir is not None \
                and self.ff_v_t is not None and 0.0 <= now - self.ff_v_t <= self.ff_timeout \
                and any(abs(v) > 1e-6 for v in self.ff_v):
            fx, fy, fz = self.ff_v
            dx, dy, dz = self.ff_dir
            if all(math.isfinite(v) for v in (fx, fy, fz, dx, dy, dz)):
                horiz = math.hypot(dx, dy)
                if horiz > MIN_HORIZ:
                    yaw_w = math.atan2(dy, dx)
                    elev = math.atan2(dz, horiz)
                    ce = max(math.cos(elev), 0.45)
                    ff_yaw = fz / (ce * ce)
                    ff_pitch = -(fx * math.sin(yaw_w) - fy * math.cos(yaw_w))
                    if math.isfinite(ff_yaw) and math.isfinite(ff_pitch):
                        vals = (ff_yaw, ff_pitch)
                        upstream_used = True

        if not upstream_used:
            if self.ff_active and len(self.ff_hist) >= 6:
                win = self.a.ff_window_sec
                hist = [h for h in self.ff_hist if now - h[0] <= win]
                if len(hist) >= 6:
                    sy = self._slope(hist, 1)
                    sp = self._slope(hist, 2)
                    tau = self.a.ff_filter_sec
                    if self.ff_lp_t > 0.0:
                        dt = now - self.ff_lp_t
                        alpha = 1.0 if tau <= 0.0 else min(1.0, dt / (tau + dt))
                        self.ff_lp_yaw += alpha * (sy - self.ff_lp_yaw)
                        self.ff_lp_pitch += alpha * (sp - self.ff_lp_pitch)
                    else:
                        self.ff_lp_yaw, self.ff_lp_pitch = sy, sp
                    self.ff_lp_t = now
                    vals = (self.ff_lp_yaw, self.ff_lp_pitch)
                else:
                    self.ff_lp_yaw = self.ff_lp_pitch = 0.0
                    self.ff_lp_t = 0.0
            else:
                self.ff_hist.clear()
                self.ff_lp_yaw = self.ff_lp_pitch = 0.0
                self.ff_lp_t = 0.0

        out.data = [vals[0], vals[1]]
        self.ff_pub.publish(out)

    def on_referee(self, m):
        """只在"裁判系统在线且 ID 有效"时转发；否则不发，让自瞄侧保持未就绪
        （RMCS 侧就仍会用它的 fallback 逻辑，不会因为我们发了 UNKNOWN 而卡住）。"""
        rid = int(m.robot_id)
        if not m.online or rid == 0 or rid == self.last_ref_id:
            return
        self.last_ref_id = rid
        self.referee_id_pub.publish(Int32(data=rid))
        self.get_logger().info(f"转发裁判系统 robot_id={rid} 给自瞄 (/sentry/referee_id)")

    def on_att(self, m):
        if len(m.gyro) != 3 or not all(
                math.isfinite(v) for v in (m.yaw, m.pitch, m.roll, *m.gyro)):
            self.att = None
            self.att_t = None
            self.clear_ff()
            return
        self.att = m
        self.att_t = time.monotonic()
        qx, qy, qz, qw = euler_to_quat(m.yaw, m.pitch, m.roll)
        out = Float64MultiArray()
        # 第 8 项是 C 板陀螺仪采样时间戳（0.25us/LSB），给硬件同步缓冲做同源匹配。
        # 老消息类型没有这个字段时退化为 0，适配器会用 steady_clock 兜底。
        stamp = float(getattr(m, "gyro_timestamp_quarter_us", 0))
        # imu_ekf publishes body XYZ; both adapters consume body XYZ unchanged.
        # Keep gyro in the quaternion's body frame (q maps body -> world).
        out.data = [qx, qy, qz, qw, m.gyro[0], m.gyro[1], m.gyro[2], stamp]
        self.imu_pub.publish(out)

    def on_cmd(self, m):
        if len(m.data) < 5:
            self.n_bad += 1
            self.clear_ff()
            self.publish_diagnostic("bad_frame")
            return
        dx, dy, dz, control, shoot = m.data[:5]
        kind = classify_frame(dx, dy, dz, control, shoot)
        if kind == "drop":
            self.n_bad += 1
            self.clear_ff()
            self.publish_diagnostic("bad_frame")
            return
        now = time.monotonic()
        if not self.feedback_fresh(now):
            self.filt.reset()
            self.clear_ff()
            self.publish_diagnostic("stale_feedback", now=now)
            return

        tracking_req = control > 0.5
        fire = 2 if shoot > 0.5 else 0
        if kind == "search":
            # 未锁定：方向可能算了也没用（可能是 NaN 占位），
            # 真正下发什么由 CommandFilter 决定（重捕迟滞要的是上一帧命令）。
            if all(math.isfinite(v) for v in (dx, dy, dz)) and math.hypot(dx, dy) >= MIN_HORIZ:
                cmd_yaw, cmd_pitch, _, _ = compute_target(
                    float(self.state.yaw), float(self.state.pitch),
                    float(self.att.yaw), float(self.att.pitch),
                    dx, dy, dz, self.a.yaw_sign, self.a.yaw_offset,
                    self.a.pitch_sign, self.a.pitch_offset)
                cmd_yaw, cmd_pitch = self.apply_adjustment(cmd_yaw, cmd_pitch)
                cmd_yaw, cmd_pitch = self.clamp(cmd_yaw, cmd_pitch)
            else:
                cmd_yaw = float(self.state.yaw)
                cmd_pitch = float(self.state.pitch)
        else:
            cmd_yaw, cmd_pitch, _, _ = compute_target(
                float(self.state.yaw), float(self.state.pitch),
                float(self.att.yaw), float(self.att.pitch),
                dx, dy, dz, self.a.yaw_sign, self.a.yaw_offset,
                self.a.pitch_sign, self.a.pitch_offset)
            cmd_yaw, cmd_pitch = self.apply_adjustment(cmd_yaw, cmd_pitch)
            cmd_yaw, cmd_pitch = self.clamp(cmd_yaw, cmd_pitch)

        if not all(math.isfinite(v) for v in (cmd_yaw, cmd_pitch)):
            self.n_bad += 1
            self.clear_ff()
            self.publish_diagnostic("bad_frame", now=now)
            return
        yaw, pitch, tracking, fire_out, act = self.filt.update(
            cmd_yaw, cmd_pitch, tracking_req, fire, now=now,
            actual_yaw=float(self.state.yaw), actual_pitch=float(self.state.pitch))
        # 被拒绝/保持的角度不能经前馈绕过 CommandFilter。
        self.ff_active = bool(tracking) and act == "accept"
        if self.ff_active:
            self.ff_dir = (dx, dy, dz)
            self.ff_hist.append((now, yaw, pitch))
        else:
            self.clear_ff()

        if act == "hold_glitch":
            self.n_glitch += 1
        elif act == "hold_loss":
            self.n_loss_hold += 1
        elif act == "search":
            self.n_search += 1
        elif act == "hold_reacq":
            self.n_reacq_hold += 1

        self.n_frames += 1
        self.last_cmd = (yaw, pitch, 1 if tracking_req else 0, shoot, dx, dy, dz, act)
        self.last_cmd_t = now
        self.send(yaw, pitch, tracking=tracking, fire=fire_out)
        self.publish_diagnostic(act, cmd_yaw, cmd_pitch, control, now)

    def publish_diagnostic(self, state, requested_yaw=math.nan, requested_pitch=math.nan,
                           control=math.nan, now=None):
        """Report the actual filter branch, never infer it from a held command.

        Layout: host monotonic seconds, state code, requested yaw/pitch, upstream
        control, attitude/state receipt ages. Timestamp is not an exposure time.
        """
        now = time.monotonic() if now is None else now
        out = Float64MultiArray()
        out.data = [float(now), float(DIAGNOSTIC_STATE[state]), float(requested_yaw),
                    float(requested_pitch), float(control),
                    now - self.att_t if self.att_t is not None else math.nan,
                    now - self.state_t if self.state_t is not None else math.nan]
        self.diagnostic_pub.publish(out)

    def clamp(self, yaw, pitch):
        """a)/b) 范围钳制：保证一定过云台侧 TargetGate。"""
        if not all(math.isfinite(v) for v in (yaw, pitch)):
            return yaw, pitch  # min(limit, NaN) 会变成 limit；保留给调用方拒绝。
        raw_yaw, raw_pitch = yaw, pitch
        yaw = max(-self.a.yaw_limit, min(self.a.yaw_limit, wrap_pi(yaw)))
        pitch = max(-self.a.pitch_limit, min(self.a.pitch_limit, pitch))
        if abs(yaw - raw_yaw) > 1e-9 or abs(pitch - raw_pitch) > 1e-9:
            self.n_clamps += 1
        return yaw, pitch

    def send(self, yaw, pitch, tracking, fire):
        c = SentryCommand()
        c.header.stamp = self.get_clock().now().to_msg()
        c.gimbal_yaw = float(yaw)
        c.gimbal_pitch = float(pitch)
        c.gimbal_valid = True
        c.tracking = bool(tracking)
        c.fire = int(fire)
        c.fric_on = False
        c.take_over = False
        self.cmd_pub.publish(c)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--yaw-sign", type=float, default=1.0)
    ap.add_argument("--yaw-offset", type=float, default=0.0)
    ap.add_argument("--pitch-sign", type=float, default=1.0)
    ap.add_argument("--pitch-offset", type=float, default=0.0)
    ap.add_argument("--yaw-limit", type=float, default=DEFAULT_YAW_LIMIT,
                    help="下发前 yaw 的绝对值上限 (rad)，必须 < 云台侧 aim_yaw_limit_rad")
    ap.add_argument("--pitch-limit", type=float, default=DEFAULT_PITCH_LIMIT,
                    help="下发前 pitch 的绝对值上限 (rad)，必须 < 云台侧 aim_pitch_limit_rad")
    ap.add_argument("--glitch-jump", type=float, default=1.2,
                    help="持续跟踪期间单帧 yaw 跳变超过此值判为脏帧 (rad)")
    ap.add_argument("--glitch-hold-sec", type=float, default=0.25,
                    help="脏帧最长保持时间 [s]（按时间不是帧数：上游是 2kHz 心跳）")
    ap.add_argument("--loss-hold-sec", type=float, default=0.30,
                    help="丢帧后维持 tracking=true 的最长时间 [s]，超时才退 SEARCH（防扫掠跑掉）")
    ap.add_argument("--loss-coast-sec", type=float, default=0.15,
                    help="短暂丢检时按最近已采纳 yaw 速度继续跟随的时间 [s]；0=原地保持")
    ap.add_argument("--loss-coast-rate", type=float, default=1.2,
                    help="短暂丢检的最大外推角速度 [rad/s]；不改变正常锁定速度上限")
    ap.add_argument("--reacq-jump", type=float, default=1.2,
                    help="丢靶重捕时，新方向离当前实际指向超过此值就先不跟（rad）；"
                         "仿真 s4：与 confirm 的比值决定「能不能跟上」，1.2/0.25 -> 临界 4.8rad/s")
    ap.add_argument("--reacq-confirm-sec", type=float, default=0.25,
                    help="可疑重捕必须连续指向同一方向这么久才承认 [s]（假目标实测只有 0.13~0.44s）")
    ap.add_argument("--reacq-near-jump", type=float, default=0.35,
                    help="允许较快重捕的 yaw/pitch 误差上限 [rad]")
    ap.add_argument("--reacq-near-confirm-sec", type=float, default=0.08,
                    help="近处连续重捕确认时长 [s]；开火仍使用完整确认窗")
    ap.add_argument("--ff-window-sec", type=float, default=0.12,
                    help="桥侧参考角速度估计的回归窗口 [s]（越长越平滑、延迟越大）")
    ap.add_argument("--ff-filter-sec", type=float, default=0.08,
                    help="前馈一阶低通时间常数 [s]（0=不滤波；太小会放大检测抖动）")
    ap.add_argument("--reacq-max-hold-sec", type=float, default=1.0,
                    help="重捕保持的上界 [s]；超时按「持续存在的真目标」放行（防无界卡死）")
    ap.add_argument("--feedback-timeout-sec", type=float, default=0.30,
                    help="姿态和云台反馈的最大接收年龄 [s]；过期后不再生成新命令")
    ap.add_argument("--ff-timeout-sec", type=float, default=0.30,
                    help="命令/上游前馈的最大接收年龄 [s]；过期前馈清零")
    args = ap.parse_args()
    rclpy.init()
    n = Bridge(args)
    last_log = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.01)
            now = time.monotonic()
            if now - last_log > 1.0:
                last_log = now
                if n.last_cmd and n.att is not None and n.state is not None:
                    y, p, c, s, dx, dy, dz, act = n.last_cmd
                    n.get_logger().info(
                        f"[autoaim] dir=({dx:+.3f},{dy:+.3f},{dz:+.3f}) ctrl={c} shoot={int(s)} act={act}"
                        f" | att yaw={n.att.yaw:+.3f} p={n.att.pitch:+.3f} state yaw={n.state.yaw:+.3f} p={n.state.pitch:+.3f}"
                        f" -> cmd yaw={y:+.3f} p={p:+.3f}"
                        f" | frames={n.n_frames} glitch={n.n_glitch} loss_hold={n.n_loss_hold}"
                        f" search={n.n_search} reacq_hold={n.n_reacq_hold}"
                        f" clamps={n.n_clamps} bad={n.n_bad}")
                else:
                    n.get_logger().info("[autoaim] 还没收到 /sentry/autoaim_out")
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
