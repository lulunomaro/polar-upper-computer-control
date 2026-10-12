#!/usr/bin/env python3
"""ROS feedback reader and loopback API for manual calibration; no publishers."""
import csv
import json
import os
from pathlib import Path
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import BoardStatus, DjiMotorStateArray, GimbalState, ImuSample, MotorCommandArray
import yaml

from model import Calibration, SERIAL, zero_request
from gimbal_settings import Settings

DATA = Path(os.environ.get("AXIS_CALIBRATION_DATA", "/data/current_board/axis_calibration"))
TEMPLATE = Path(os.environ.get("AXIS_CALIBRATION_TEMPLATE", "/axis/template.yaml"))
LOCK = threading.RLock()
CAL = Calibration()
LAST_SAVED = None


def atomic_write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, name = tempfile.mkstemp(prefix=".axis-", dir=path.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            stream.write(text)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(name, path)
    finally:
        if os.path.exists(name):
            os.unlink(name)


class API(BaseHTTPRequestHandler):
    def reply(self, code, value):
        body = json.dumps(value, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        with LOCK:
            if self.path == '/settings':
                try:
                    self.reply(200, Settings(DATA, atomic_write).read())
                except (ValueError, KeyError, TypeError, OSError, RuntimeError) as exc:
                    self.reply(503, {'ok': False, 'message': str(exc)})
                return
            if self.path == "/state":
                state = CAL.status()
                state["saved"] = LAST_SAVED
                self.reply(200, state)
            elif self.path == "/export":
                path = DATA / "axis_calibration.json"
                if path.is_file():
                    self.reply(200, json.loads(path.read_text(encoding="utf-8")))
                else:
                    self.reply(404, {"ok": False, "error": "尚未保存标定。"})
            else:
                self.reply(404, {"ok": False, "error": "unknown endpoint"})

    def do_POST(self):
        global LAST_SAVED
        if self.path == '/settings':
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 2048:
                    raise ValueError('请求长度无效。')
                values = json.loads(self.rfile.read(size))
                with LOCK:
                    self.reply(200, Settings(DATA, atomic_write).apply(values))
            except (ValueError, KeyError, TypeError, OSError, RuntimeError) as exc:
                self.reply(409, {'ok': False, 'message': str(exc)})
            return
        if self.path != "/action":
            self.reply(404, {"ok": False, "error": "unknown endpoint"})
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 2048:
                raise ValueError("请求长度无效。")
            values = json.loads(self.rfile.read(size))
            if not isinstance(values, dict) or set(values) - {"operation", "revision", "direction", "target_deg"}:
                raise ValueError("请求字段无效。")
            with LOCK:
                CAL.action(values.get("operation"), values.get("revision"),
                           values.get("direction"), values.get("target_deg", 10))
                if values.get("operation") == "save":
                    result = CAL.proposal()
                    config = yaml.safe_load(TEMPLATE.read_text(encoding="utf-8"))
                    if config["sentry_bridge"]["ros__parameters"]["board_serial"] != SERIAL:
                        raise ValueError("模板不是当前小云台配置，未保存。")
                    config["gimbal_controller"]["ros__parameters"].update(result["controller_parameters"])
                    text = yaml.safe_dump(config, allow_unicode=True, sort_keys=False)
                    import hashlib
                    result["controller_config_sha256"] = hashlib.sha256(text.encode("utf-8")).hexdigest()
                    atomic_write(DATA / "current_board.calibrated.yaml", text)
                    atomic_write(DATA / "axis_calibration.json", json.dumps(result, ensure_ascii=False, indent=2) + "\n")
                    atomic_write(DATA.parent.parent / "automatic_state.json", json.dumps({
                        "phase": "mechanical_saved", "running": False, "pid_updated": False,
                        "mechanical_calibration_complete": True, "calibration_complete": False,
                        "message": "机械角度和范围已保存；驱动方向与相机坐标待验证，输出仍关闭。"
                    }, ensure_ascii=False, indent=2) + "\n")
                    LAST_SAVED = {"wall_time_s": result["saved_wall_time_s"],
                                  "mechanical_calibration_complete": True,
                                  "motor_drive_direction_verified": False}
                    CAL.revision += 1
                    CAL.message = "机械角度、方向和范围已保存。输出仍关闭；配置在下次启动时加载。"
                atomic_write(DATA / "draft.json", json.dumps(
                    {"board_serial": SERIAL, "center": CAL.center, "points": CAL.points},
                    ensure_ascii=False, indent=2) + "\n")
                self.reply(200, {"ok": True, "state": CAL.status(), "saved": LAST_SAVED})
        except (ValueError, KeyError, TypeError, OSError) as exc:
            self.reply(409, {"ok": False, "error": str(exc)})

    def log_message(self, *args):
        pass


def main():
    global LAST_SAVED
    if os.environ.get("ROS_DOMAIN_ID") != "43":
        raise SystemExit("Axis calibration requires isolated ROS domain 43")
    DATA.mkdir(parents=True, exist_ok=True)
    try:
        path = DATA / "draft.json"
        if path.is_file():
            draft = json.loads(path.read_text(encoding="utf-8"))
            if draft.get("board_serial") == SERIAL:
                CAL.restore(draft)
                CAL.message = "已恢复之前记录的中位和端点。若机械安装已改变，请重新记录中位。"
        path = DATA / "axis_calibration.json"
        if path.is_file():
            saved = json.loads(path.read_text(encoding="utf-8"))
            if saved.get("board_serial") == SERIAL:
                LAST_SAVED = {"wall_time_s": saved["saved_wall_time_s"],
                              "mechanical_calibration_complete": True,
                              "motor_drive_direction_verified": False}
    except (ValueError, KeyError, TypeError, OSError):
        CAL.center, CAL.points = None, {}
    rclpy.init()
    node = rclpy.create_node("camera_axis_calibration_reader")

    def motors(msg):
        with LOCK:
            for m in msg.motors:
                if m.can_bus == 1 and m.motor_type == 2 and m.motor_id in (1, 2):
                    CAL.motor("yaw" if m.motor_id == 1 else "pitch", m.raw_ecd, m.angle, m.online, m.velocity)

    def board(msg):
        with LOCK:
            CAL.board = (time.monotonic(), bool(msg.connected), msg.board_serial)

    def controller(msg):
        with LOCK:
            CAL.controller = (time.monotonic(), bool(msg.output_enabled), bool(msg.output_active))

    def commands(msg):
        with LOCK:
            selected = [m for m in msg.commands if m.can_bus == 1 and m.motor_type == 2 and m.motor_id in (1, 2)]
            CAL.commands = (time.monotonic(), len(selected) == 2 and all(zero_request(m.control_torque) for m in selected))

    def imu(msg):
        with LOCK:
            CAL.gyro(msg.gyro_raw, msg.gyro_timestamp_quarter_us)

    for kind, topic, callback in (
            (DjiMotorStateArray, "/sentry/motors", motors),
            (BoardStatus, "/sentry/board_status", board),
            (GimbalState, "/sentry/gimbal/state", controller),
            (MotorCommandArray, "/sentry/gimbal/motor_commands", commands),
            (ImuSample, "/sentry/imu", imu)):
        node.create_subscription(kind, topic, callback, qos_profile_sensor_data)
    server = ThreadingHTTPServer(("127.0.0.1", 18081), API)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    trace = DATA / ("manual_trace_" + time.strftime("%Y%m%d_%H%M%S") + ".csv")
    stream = trace.open("w", newline="", encoding="utf-8")
    writer = csv.writer(stream)
    writer.writerow(["wall_time_s", "receipt_monotonic_s", "age_ms", "axis", "raw_ecd", "angle_rad", "online", "revision", "gesture"])

    def record():
        with LOCK:
            if CAL.center is not None:
                for axis, m in CAL.motors.items():
                    age = time.monotonic() - m["time"]
                    writer.writerow([time.time(), m["time"], age * 1000, axis, m["ecd"], m["angle"],
                                     m["online"] and age <= 0.25, CAL.revision,
                                     CAL.active["direction"] if CAL.active else ""])
                stream.flush()
    node.create_timer(0.1, record)
    print("Manual calibration reader online at 127.0.0.1:18081; no actuator publishers.", flush=True)
    try:
        rclpy.spin(node)
    finally:
        server.shutdown()
        stream.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
