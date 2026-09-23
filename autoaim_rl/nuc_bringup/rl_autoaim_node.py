#!/usr/bin/env python3
"""RL 自瞄上线节点 v2 —— 100Hz 控制环 + 100Hz CSV 记录。

v1 的问题（实机日志确认）：
  * 控制环跟着 RTSP 帧率走 = ~19Hz，而策略训练在 100Hz；
  * RL 链自带检测器大量 det=0，track 主要靠 0.8s 保持撑着 -> 观测是冻结的；
  * 拿着冻结观测 + 不自洽的云台反馈 -> 策略持续满速 -> tgt_yaw 满世界乱跑。

v2 的改法：
  * 感知（检测）按帧率跑，控制按 **100Hz** 跑，喂最近一次检测（detections= 参数）；
  * 只有"新鲜检测"（< FRESH_HOLD 秒）才允许积分角速度，否则**保持角度不动**；
  * 每一拍写 CSV（100Hz），字段见 CSV_COLUMNS。

安全：开火恒 0；速率/行程限幅；NaN 兜底；/tmp/rl_aa/stop 停止发布。
"""
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, "/tmp/rl_aa")
sys.path.insert(0, "/tmp/rl_aa/sim2real")
import ov_ort                      # noqa: E402
sys.modules["onnxruntime"] = ov_ort

import cv2                         # noqa: E402
import rclpy                       # noqa: E402
from rclpy.node import Node        # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from sentry_msgs.msg import GimbalState, SentryCommand  # noqa: E402
from autoaim_pipeline import AutoAimPipeline, CameraModel, N_ARMOR, PLATE_FEATURE_DIM, OBS_BASE  # noqa: E402

RTSP = "rtsp://127.0.0.1:8554/autoaim"
DETECTOR = "/ws/install/share/rmcs_auto_aim_v2/shenzhen-0708.onnx"
POLICY = "/tmp/rl_aa/deploy/autoaim_actor_isaac_rl_v13.onnx"
STOP_FILE = "/tmp/rl_aa/stop"
TRACE = "/tmp/rl_aa/trace.csv"

CTRL_HZ = 100.0
CTRL_DT = 1.0 / CTRL_HZ
MAX_YAW_RATE = 1.5
MAX_PITCH_RATE = 0.9
YAW_RANGE = 1.2
PITCH_RANGE = 0.7
LOSS_HOLD = 0.30
FRESH_HOLD = 0.20          # 只有这么久内有新检测，才允许动

CSV_COLUMNS = (["t", "frame_new", "det", "slots", "fresh_age", "tracking", "fire_req"]
               + [p for i in range(N_ARMOR) for p in (f"v{i}", f"az{i}", f"el{i}", f"rng{i}")]
               + ["a0", "a1", "a2", "yr", "pr", "tgt_yaw", "tgt_pitch",
                  "g_yaw", "g_pitch", "g_vy", "g_vp"])


def clampf(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


class RLNode(Node):
    def __init__(self):
        super().__init__("rl_autoaim")
        self.st = None
        self.create_subscription(GimbalState, "/sentry/gimbal/state", self._on_state,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(
            SentryCommand, "/sentry/command",
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

    def _on_state(self, m):
        self.st = m


def perception_thread(pipe, shared, stop_evt):
    """独立线程：读 RTSP + 检测。控制环只读 shared，不被检测阻塞。"""
    cap = cv2.VideoCapture(RTSP)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    while not stop_evt.is_set():
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.005)
            continue
        dets = pipe.detect(frame)
        now = time.monotonic()
        if dets:
            shared["dets"] = dets
            shared["fresh_t"] = now
            shared["nfresh"] += 1
        elif now - shared["fresh_t"] > 0.5:
            shared["dets"] = []
        shared["nframes"] += 1
    cap.release()


def main():
    os.makedirs("/tmp/rl_aa", exist_ok=True)
    rclpy.init()
    node = RLNode()

    cam = CameraModel(fx=1722.231837421459, fy=1724.876404292754,
                      cx=701.3056440882832, cy=564.5821718351237,
                      distortion=np.array([-0.064232403853946, -0.087667493884102,
                                           0.0, 0.0, 0.792381808294582]))
    pipe = AutoAimPipeline(DETECTOR, POLICY, camera=cam, bullet_speed=22.5,
                           yaw_rate_max=2.4, pitch_rate_max=1.75)
    node.get_logger().info(f"RL sessions: detector={pipe.detector.device} policy={pipe.policy.device}")

    shared = {"dets": [], "fresh_t": 0.0, "nfresh": 0, "nframes": 0}
    stop_evt = threading.Event()
    th = threading.Thread(target=perception_thread, args=(pipe, shared, stop_evt), daemon=True)
    th.start()
    time.sleep(1.0)
    node.get_logger().info(f"perception thread up; control {CTRL_HZ:.0f}Hz; trace {TRACE}")

    csv = open(TRACE, "w")
    csv.write(",".join(CSV_COLUMNS) + "\n")

    cached_dets, fresh_t = [], 0.0
    tgt_yaw = tgt_pitch = None
    origin = None
    last_track = 0.0
    last_ctrl = time.monotonic()
    last_perc = 0.0
    t0 = last_ctrl
    nctrl = ntrack = nfresh = 0
    last_log = 0.0
    new_frame = False

    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.0)
        if os.path.exists(STOP_FILE):
            time.sleep(0.1)
            continue
        now = time.monotonic()

        cached_dets = shared["dets"]
        fresh_t = shared["fresh_t"]
        nfresh = shared["nfresh"]

        # ---- 控制：固定 100Hz ----
        if now - last_ctrl < CTRL_DT:
            continue
        st = node.st
        if st is None:
            time.sleep(0.01)
            continue
        dt = clampf(now - last_ctrl, 1e-3, 0.05)
        last_ctrl = now
        nctrl += 1

        cmd = pipe.update(None, t=now - t0, yaw=float(st.yaw), pitch=float(st.pitch),
                          yaw_rate=float(st.yaw_velocity), pitch_rate=float(st.pitch_velocity),
                          detections=cached_dets)

        yr = clampf(float(cmd.yaw_rate), -MAX_YAW_RATE, MAX_YAW_RATE)
        pr = clampf(float(cmd.pitch_rate), -MAX_PITCH_RATE, MAX_PITCH_RATE)
        if not (math.isfinite(yr) and math.isfinite(pr)):
            yr = pr = 0.0

        fresh_age = now - fresh_t
        if cmd.tracking:
            last_track = now
            ntrack += 1
        tracking = (now - last_track) < LOSS_HOLD
        can_move = freshness_ok = (fresh_age < FRESH_HOLD) and bool(cached_dets)

        if not tracking or not can_move:
            tgt_yaw = float(st.yaw)
            tgt_pitch = float(st.pitch)
            origin = (tgt_yaw, tgt_pitch)
            if can_move:
                yr = pr = 0.0
        else:
            if origin is None:
                origin = (float(st.yaw), float(st.pitch))
                tgt_yaw, tgt_pitch = origin
            tgt_yaw = clampf(tgt_yaw + yr * dt, origin[0] - YAW_RANGE, origin[0] + YAW_RANGE)
            tgt_pitch = clampf(tgt_pitch + pr * dt, origin[1] - PITCH_RANGE, origin[1] + PITCH_RANGE)

        msg = SentryCommand()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.gimbal_yaw = float(tgt_yaw)
        msg.gimbal_pitch = float(tgt_pitch)
        msg.gimbal_valid = True
        msg.tracking = bool(tracking)
        msg.fire = 0
        msg.fric_on = False
        msg.take_over = False
        node.pub.publish(msg)

        obs = pipe.fifo[-1] if pipe.fifo else np.zeros(OBS_BASE + PLATE_FEATURE_DIM * N_ARMOR + 3)
        row = [f"{now - t0:.4f}", int(new_frame), len(cached_dets), cmd.slots_seen,
               f"{fresh_age:.3f}", int(tracking), int(cmd.fire)]
        for i in range(N_ARMOR):
            s = OBS_BASE + i * PLATE_FEATURE_DIM
            row += [f"{obs[s]:.2f}", f"{obs[s+1]:.4f}", f"{obs[s+2]:.4f}", f"{obs[s+3]:.4f}"]
        row += [f"{a:.4f}" for a in pipe.last_action]
        row += [f"{yr:.4f}", f"{pr:.4f}", f"{tgt_yaw:.4f}", f"{tgt_pitch:.4f}",
                f"{float(st.yaw):.4f}", f"{float(st.pitch):.4f}",
                f"{float(st.yaw_velocity):.4f}", f"{float(st.pitch_velocity):.4f}"]
        csv.write(",".join(str(x) for x in row) + "\n")
        new_frame = False

        if now - last_log > 5.0:
            last_log = now
            csv.flush()
            node.get_logger().info(
                f"ctrl={nctrl} ({nctrl/(now-t0):.0f}Hz) track={100.0*ntrack/max(nctrl,1):.1f}% "
                f"fresh_dets={nfresh} det={len(cached_dets)} slots={cmd.slots_seen} "
                f"age={fresh_age:.2f} yr={yr:+.2f} pr={pr:+.2f}")

    csv.close()
    cap.release()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()


