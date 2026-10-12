"""Manual encoder calibration. No actuator commands or output authorization."""
from collections import deque
import math
import statistics
import time

SERIAL = "D4-B14D-9BA6-62BD-82C8-8C87-0F94"
DIRECTIONS = {"left": ("yaw", -1), "right": ("yaw", 1),
              "up": ("pitch", 1), "down": ("pitch", -1)}


def encoder_delta(current, origin):
    return ((int(current) - int(origin) + 4096) % 8192 - 4096) * 360.0 / 8192


def zero_request(value):
    # The deployed bridge translates the controller's disabled NaN request to zero.
    # Infinity is not that protocol marker and is never accepted here.
    return value == 0 or math.isnan(value)


class Calibration:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.motors = {}
        self.samples = {a: deque(maxlen=250) for a in ("yaw", "pitch")}
        self.board = (0.0, False, "")
        self.controller = (0.0, True, True)
        self.commands = (0.0, False)
        self.center = None
        self.points = {}
        self.active = None
        self.revision = 0
        self.gyro_history = deque(maxlen=1000)
        self.gyro_bias = [0.0] * 3
        self.imu_stamp = None
        self.message = "先把镜头大致放在机械中位，再记录中位。"

    def motor(self, axis, ecd, angle, online, velocity=0.0):
        now = self.clock()
        if not (0 <= int(ecd) < 8192 and math.isfinite(angle)):
            online = False
        self.motors[axis] = dict(time=now, ecd=int(ecd), angle=float(angle),
                                 online=bool(online), velocity=float(velocity))
        if online:
            self.samples[axis].append((now, int(ecd)))

    def restore(self, draft):
        if draft.get("board_serial") != SERIAL:
            raise ValueError("Calibration belongs to a different board")
        center, points = draft.get("center"), draft.get("points", {})
        if center is not None:
            if set(center) != {"yaw", "pitch"}:
                raise ValueError("Invalid center axes")
            for value in center.values():
                if not 0 <= value["ecd"] < 8192 or not math.isfinite(value["angle_rad"]):
                    raise ValueError("Invalid center")
        if not isinstance(points, dict) or set(points) - set(DIRECTIONS) or (points and center is None):
            raise ValueError("Invalid endpoints")
        for value in points.values():
            if not math.isfinite(value["raw_deg"]) or not 2 <= abs(value["raw_deg"]) <= 45:
                raise ValueError("Invalid endpoint angle")
        self.center, self.points = center, points
        self.active = None

    def gyro(self, raw, stamp):
        now = self.clock()
        rates = [float(v) / 16.384 for v in raw]  # BMI088 +/-2000 deg/s.
        self.gyro_history.append((now, rates))
        if self.imu_stamp is not None and self.active is not None:
            dt = ((int(stamp) - self.imu_stamp) & 0xFFFFFFFF) * 0.25e-6
            if 0 < dt <= 0.05:
                for i in range(3):
                    self.active["gyro_integral_deg"][i] += (rates[i] - self.gyro_bias[i]) * dt
                self.active["imu_samples"] += 1
        self.imu_stamp = int(stamp)

    def guard(self):
        now = self.clock()
        if now - self.board[0] > 0.5 or not self.board[1] or self.board[2] != SERIAL:
            return "当前小云台 C 板未连接，或板身份不匹配。"
        if now - self.controller[0] > 0.3 or self.controller[1] or self.controller[2]:
            return "云台输出未确认关闭；暂不能记录。"
        if now - self.commands[0] > 0.3 or not self.commands[1]:
            return "电机零输出反馈未就绪；暂不能记录。"
        for axis in ("yaw", "pitch"):
            m = self.motors.get(axis)
            if not m or not m["online"] or now - m["time"] > 0.25:
                return f"{axis} 电机离线或反馈过期，请检查电池供电。"
        return ""

    def stable(self, axis):
        now = self.clock()
        samples = [(t, e) for t, e in self.samples[axis] if now - t <= 0.4]
        if len(samples) < 5 or samples[-1][0] - samples[0][0] < 0.3:
            return False
        base = samples[0][1]
        values = [encoder_delta(e, base) for _, e in samples]
        return max(values) - min(values) <= 0.25

    def relative(self, axis):
        if self.center is None or axis not in self.motors:
            return None
        return encoder_delta(self.motors[axis]["ecd"], self.center[axis]["ecd"])

    def signs(self):
        result = {}
        for axis in ("yaw", "pitch"):
            for direction, (a, physical_sign) in DIRECTIONS.items():
                if a == axis and direction in self.points:
                    result[axis] = physical_sign * (1 if self.points[direction]["raw_deg"] > 0 else -1)
                    break
        return result

    def check_excursion(self):
        if self.center is not None and any(abs(self.relative(a) or 0) > 90 for a in ("yaw", "pitch")):
            if self.active is not None:
                self.active = None
                self.revision += 1
            self.message = "检测到相对中位超过 90°，本次手势已取消；请手动回中。"
            return False
        return True

    def action(self, operation, revision, direction=None, target_deg=10):
        if isinstance(revision, bool) or revision != self.revision:
            raise ValueError("页面状态已变化，请刷新后再操作。")
        if operation == "cancel":
            self.active = None
            self.revision += 1
            self.message = "当前手势已取消，已记录的端点保留。"
            return
        error = self.guard()
        if error:
            if self.active is not None:
                self.active = None
                self.revision += 1
            raise ValueError(error)
        if operation == "center":
            if not all(self.stable(a) for a in ("yaw", "pitch")):
                raise ValueError("请放稳约半秒，再记录中位。")
            self.center = {a: {"ecd": m["ecd"], "angle_rad": m["angle"]}
                           for a, m in self.motors.items()}
            self.points = {}
            self.active = None
            recent = [v for t, v in self.gyro_history if self.clock() - t <= 0.5]
            if recent:
                self.gyro_bias = [statistics.median(v[i] for v in recent) for i in range(3)]
            self.revision += 1
            self.message = "中位已记录。选择方向，再用手转动镜头；不需要举装甲板。"
            return
        if self.center is None:
            raise ValueError("请先记录机械中位。")
        if not self.check_excursion():
            raise ValueError(self.message)
        if operation == "begin":
            if self.active is not None:
                raise ValueError("先完成或取消当前手势。")
            if direction not in DIRECTIONS:
                raise ValueError("方向必须为 left/right/up/down。")
            if isinstance(target_deg, bool) or not isinstance(target_deg, (int, float)) or not math.isfinite(target_deg) or not 2 <= target_deg <= 45:
                raise ValueError("提示角度须在 2–45° 内，推荐先用 10°。")
            if any(abs(self.relative(a)) > 2 for a in ("yaw", "pitch")):
                raise ValueError("请先将两轴回到中位附近（±2°），页面会实时显示。")
            self.active = dict(direction=direction, target_deg=float(target_deg),
                               started=self.clock(), gyro_integral_deg=[0.0] * 3, imu_samples=0)
            self.revision += 1
            self.message = "按所选方向手动转动；目标角度只是提示，可提前停下记录可用边界。"
            return
        if operation == "finish":
            if self.active is None:
                raise ValueError("先选择一个方向开始记录。")
            axis, physical_sign = DIRECTIONS[self.active["direction"]]
            other = "pitch" if axis == "yaw" else "yaw"
            raw = self.relative(axis)
            if abs(raw) < 2 or abs(raw) > 45:
                raise ValueError("本方向需移动 2–45°；先停在你确认可用的位置。")
            if abs(self.relative(other)) > 2:
                raise ValueError("另一轴离开了中位超过 2°，请保持单轴转动。")
            if not self.stable(axis):
                raise ValueError("请在当前位置放稳约半秒再记录。")
            for label, point in self.points.items():
                a, sign = DIRECTIONS[label]
                if a == axis and label != self.active["direction"] and sign != physical_sign and point["raw_deg"] * raw >= 0:
                    raise ValueError("两个方向落在中位同一侧，请检查选的方向和中位。")
            direction = self.active["direction"]
            self.points[direction] = dict(raw_deg=raw, actual_deg=abs(raw),
                ecd=self.motors[axis]["ecd"], angle_rad=self.motors[axis]["angle"],
                target_deg=self.active["target_deg"], gyro_integral_deg=self.active["gyro_integral_deg"],
                imu_samples=self.active["imu_samples"], recorded_wall_time_s=time.time())
            self.active = None
            self.revision += 1
            self.message = "端点已记录。手动回中，再选择下一个方向。"
            return
        if operation != "save":
            raise ValueError("未知操作。")
        self.proposal()  # Validate before the service writes files.

    def proposal(self):
        if self.center is None or set(self.points) != set(DIRECTIONS):
            raise ValueError("请完成中位及左、右、上、下四个端点。")
        if self.active is not None:
            raise ValueError("先结束当前手势，再保存。")
        params = {"enable_output": False, "yaw_output_sign": 0.0, "pitch_output_sign": 0.0,
                  "yaw_mid": self.center["yaw"]["angle_rad"],
                  "pitch_mid": self.center["pitch"]["angle_rad"], "yaw_travel_limit_enabled": True}
        for axis, pair in (("yaw", ("left", "right")), ("pitch", ("up", "down"))):
            values = [self.points[p]["raw_deg"] for p in pair]
            if values[0] * values[1] >= 0 or max(values) - min(values) > 90:
                raise ValueError(f"{axis} 端点不在中位两侧，或总行程超过 90°。")
            if min(abs(v) for v in values) < 2:
                raise ValueError("每侧至少保留 2° 的已测可用范围。")
            params[axis + "_lower_limit"] = math.radians(min(values) + 1.0)
            params[axis + "_upper_limit"] = math.radians(max(values) - 1.0)
        return dict(schema=1, board_serial=SERIAL, method="manual_encoder_endpoints",
                    center=self.center, points=self.points, encoder_physical_signs=self.signs(),
                    mechanical_calibration_complete=True, motor_drive_direction_verified=False,
                    camera_imu_extrinsic_verified=False, controller_parameters=params,
                    saved_wall_time_s=time.time())

    def status(self):
        self.check_excursion()
        if self.guard() and self.active is not None:
            self.active = None
            self.revision += 1
            self.message = "反馈中断，当前手势已取消；已记录端点保留。恢复后回中再开始。"
        now = self.clock()
        signs = self.signs()
        axes = {}
        for a in ("yaw", "pitch"):
            m = self.motors.get(a)
            raw = self.relative(a)
            axes[a] = dict(raw_relative_deg=raw,
                physical_deg=raw * signs[a] if raw is not None and a in signs else None,
                direction_known=a in signs, online=bool(m and m["online"] and now - m["time"] <= 0.25),
                age_ms=(now - m["time"]) * 1000 if m else None, stable=self.stable(a))
        active = None
        if self.active is not None:
            a, sign = DIRECTIONS[self.active["direction"]]
            raw = self.relative(a)
            active = dict(direction=self.active["direction"], target_deg=self.active["target_deg"],
                          actual_deg=abs(raw or 0), target_error_deg=self.active["target_deg"] - abs(raw or 0))
        return dict(revision=self.revision, server_wall_time_s=time.time(), board_serial=self.board[2],
                    ready=not bool(self.guard()), reason=self.guard(), center=self.center,
                    axes=axes, active=active, points=self.points, message=self.message,
                    can_save=self.center is not None and set(self.points) == set(DIRECTIONS) and self.active is None,
                    mode="manual", motor_commands_published=False)
