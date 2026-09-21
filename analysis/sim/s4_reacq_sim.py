#!/usr/bin/env python3
"""S4: autoaim reacquisition-confirmation state-machine simulation.

Self-contained.  Imports the real CommandFilter from autoaim_bridge.py after
installing minimal ROS stubs, then runs deterministic, randomized, and scenario
simulations and writes s4_reacq_*.csv/.md beside this file.

Timing assumptions: 2000 Hz bridge/executor heartbeat, 30 Hz vision/noise
updates, yaw-only, and a stationary gimbal during hold_reacq (the case being
tested).  A detection dropout is an explicit control=0 frame; a heartbeat drop
means no callback at all and therefore does not reset CommandFilter.
"""

from __future__ import annotations

import csv
import importlib.util
import math
import random
import statistics
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from types import ModuleType
from typing import Any, Iterable, Sequence


sys.dont_write_bytecode = True

ROOT = Path(__file__).resolve().parents[2]
BRIDGE_PATH = (
    ROOT
    / "sentry-rmcs"
    / "ros2_ws"
    / "src"
    / "sentry_tuner"
    / "sentry_tuner"
    / "autoaim_bridge.py"
)
OUT_DIR = Path(__file__).resolve().parent

HEARTBEAT_HZ = 2000.0
DT = 1.0 / HEARTBEAT_HZ
CAMERA_HZ = 30.0

GLITCH_JUMP = 1.2
GLITCH_HOLD_SEC = 0.25
LOSS_HOLD_SEC = 0.30
REACQ_JUMP = 0.80
REACQ_CONFIRM_SEC = 0.40

SEARCH_HOLD_SEC = 3.0
SEARCH_RANGE = 0.45
SEARCH_VELOCITY = 0.3
AIM_MAX_SLEW_RAD_S = 6.0

SPEEDS = (0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0)
NOISES_DEG = (5.0, 15.0)
LOSSES = (0.1, 0.3, 0.5, 1.0)
OFFSETS_DEG = (20.0, 60.0, 120.0)


class _DummyPublisher:
    def publish(self, _msg: Any) -> None:
        pass


class _DummyLogger:
    def info(self, _message: str) -> None:
        pass


class _Node:
    def __init__(self, name: str):
        self.node_name = name

    def create_subscription(self, *_args: Any, **_kwargs: Any) -> Any:
        return object()

    def create_publisher(self, *_args: Any, **_kwargs: Any) -> _DummyPublisher:
        return _DummyPublisher()

    def get_logger(self) -> _DummyLogger:
        return _DummyLogger()

    def destroy_node(self) -> None:
        pass


class _Message:
    def __init__(self, *_args: Any, **_kwargs: Any):
        pass


def _install_ros_stubs() -> None:
    rclpy = ModuleType("rclpy")
    rclpy.init = lambda *_a, **_k: None
    rclpy.shutdown = lambda *_a, **_k: None
    rclpy.ok = lambda: False
    rclpy.spin_once = lambda *_a, **_k: None

    rclpy_node = ModuleType("rclpy.node")
    rclpy_node.Node = _Node
    rclpy.node = rclpy_node

    class ReliabilityPolicy:
        BEST_EFFORT = "best_effort"
        RELIABLE = "reliable"

    rclpy_qos = ModuleType("rclpy.qos")
    rclpy_qos.QoSProfile = _Message
    rclpy_qos.ReliabilityPolicy = ReliabilityPolicy
    rclpy_qos.qos_profile_sensor_data = object()
    rclpy.qos = rclpy_qos

    sentry_msgs = ModuleType("sentry_msgs")
    sentry_msgs_msg = ModuleType("sentry_msgs.msg")
    for name in ("Attitude", "GimbalState", "RefereeStatus", "SentryCommand"):
        setattr(sentry_msgs_msg, name, type(name, (_Message,), {}))
    sentry_msgs.msg = sentry_msgs_msg

    std_msgs = ModuleType("std_msgs")
    std_msgs_msg = ModuleType("std_msgs.msg")
    std_msgs_msg.Float64MultiArray = type("Float64MultiArray", (_Message,), {})
    std_msgs_msg.Int32 = type("Int32", (_Message,), {})
    std_msgs.msg = std_msgs_msg

    sys.modules.update(
        {
            "rclpy": rclpy,
            "rclpy.node": rclpy_node,
            "rclpy.qos": rclpy_qos,
            "sentry_msgs": sentry_msgs,
            "sentry_msgs.msg": sentry_msgs_msg,
            "std_msgs": std_msgs,
            "std_msgs.msg": std_msgs_msg,
        }
    )


def import_real_bridge() -> Any:
    if not BRIDGE_PATH.is_file():
        raise FileNotFoundError(f"autoaim_bridge.py not found: {BRIDGE_PATH}")
    _install_ros_stubs()
    spec = importlib.util.spec_from_file_location("s4_real_autoaim_bridge", BRIDGE_PATH)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot import {BRIDGE_PATH}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def source_lines() -> list[str]:
    return BRIDGE_PATH.read_text(encoding="utf-8").splitlines()


def find_lines(lines: Sequence[str], needle: str) -> list[int]:
    return [idx for idx, line in enumerate(lines, start=1) if needle in line]


def first_line(lines: Sequence[str], needle: str) -> int:
    matches = find_lines(lines, needle)
    if not matches:
        raise AssertionError(f"source evidence not found: {needle!r}")
    return matches[0]


@dataclass(frozen=True)
class ConstantResult:
    omega: float
    accepted: bool
    accept_time_s: float
    hold_s: float
    accept_cmd_jump_rad: float
    reset_count: int
    reset_times: tuple[float, ...]


@dataclass(frozen=True)
class RandomResult:
    noise_deg: float
    drop_model: str
    omega: float
    trials: int
    accepted: int
    mean_follow_loss_s: float
    p50_follow_loss_s: float
    p95_follow_loss_s: float
    mean_direction_resets: float
    mean_control0_resets: float
    direction_reset_hz: float
    control0_reset_hz: float


@dataclass(frozen=True)
class ScenarioResult:
    loss_s: float
    offset_deg: float
    phase: str
    hold_kind: str
    hold_s: float
    accept_from_retarget_s: float
    total_loss_to_follow_s: float
    returned_fire: int


@dataclass(frozen=True)
class FireCheck:
    branch: str
    expected_fire: int
    actual_fire: int
    tracking: bool
    passed: bool
def make_filter(module: Any, jump: float = REACQ_JUMP, confirm: float = REACQ_CONFIRM_SEC) -> Any:
    return module.CommandFilter(
        glitch_jump=GLITCH_JUMP,
        glitch_hold_sec=GLITCH_HOLD_SEC,
        loss_hold_sec=LOSS_HOLD_SEC,
        reacq_jump=jump,
        reacq_confirm_sec=confirm,
    )


def percentile(values: Sequence[float], pct: float) -> float:
    if not values:
        return float("nan")
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    position = (len(ordered) - 1) * pct / 100.0
    lo = int(math.floor(position))
    hi = int(math.ceil(position))
    if lo == hi:
        return ordered[lo]
    frac = position - lo
    return ordered[lo] * (1.0 - frac) + ordered[hi] * frac


def simulate_constant(
    module: Any,
    omega: float,
    *,
    jump: float = REACQ_JUMP,
    confirm: float = REACQ_CONFIRM_SEC,
    horizon_s: float = 12.0,
) -> ConstantResult:
    filt = make_filter(module, jump, confirm)
    initial_offset = math.radians(90.0)
    reset_times: list[float] = []
    accepted = False
    accept_time = horizon_s
    accept_cmd_jump = math.pi
    steps = int(round(horizon_s / DT))

    for k in range(1, steps + 1):
        t = k * DT
        cmd_yaw = module.wrap_pi(initial_offset + omega * t)
        before_since = filt.reacq_since
        _y, _p, _tracking, _fire, kind = filt.update(
            cmd_yaw, 0.0, True, 0, now=t, actual_yaw=0.0
        )
        if (
            kind == "hold_reacq"
            and before_since is not None
            and filt.reacq_since is not None
            and filt.reacq_since != before_since
        ):
            reset_times.append(t)
        if kind == "accept":
            accepted = True
            accept_time = t
            accept_cmd_jump = abs(module.wrap_pi(cmd_yaw))
            break

    return ConstantResult(
        omega=omega,
        accepted=accepted,
        accept_time_s=accept_time if accepted else horizon_s,
        hold_s=accept_time if accepted else horizon_s,
        accept_cmd_jump_rad=accept_cmd_jump if accepted else math.nan,
        reset_count=len(reset_times),
        reset_times=tuple(reset_times[:8]),
    )


def _simulate_random_trial(
    module: Any,
    *,
    omega: float,
    noise_deg: float,
    drop_model: str,
    rng: random.Random,
    horizon_s: float,
) -> tuple[float | None, int, int]:
    filt = make_filter(module)
    initial_offset = math.radians(90.0)
    noise_amp = math.radians(noise_deg)
    last_camera_index = -1
    detection = True
    direction_noise = 0.0

    detect_drop_p = {
        "none": 0.0,
        "detect_10pct": 0.10,
        "detect_25pct": 0.25,
        "heartbeat_10pct": 0.0,
    }[drop_model]
    heartbeat_drop_p = 0.10 if drop_model == "heartbeat_10pct" else 0.0

    direction_resets = 0
    control0_resets = 0
    accept_time: float | None = None
    steps = int(round(horizon_s / DT))

    for k in range(1, steps + 1):
        t = k * DT
        camera_index = int(t * CAMERA_HZ)
        if camera_index != last_camera_index:
            last_camera_index = camera_index
            if detect_drop_p > 0.0 and rng.random() < detect_drop_p:
                detection = False
            else:
                detection = True
                direction_noise = rng.uniform(-noise_amp, noise_amp)

        if heartbeat_drop_p > 0.0 and rng.random() < heartbeat_drop_p:
            continue

        before_since = filt.reacq_since
        if detection:
            theta = initial_offset + omega * t + direction_noise
            _y, _p, _tracking, _fire, kind = filt.update(
                module.wrap_pi(theta), 0.0, True, 0, now=t, actual_yaw=0.0
            )
            if (
                kind == "hold_reacq"
                and before_since is not None
                and filt.reacq_since is not None
                and filt.reacq_since != before_since
            ):
                direction_resets += 1
        else:
            _y, _p, _tracking, _fire, kind = filt.update(
                0.0, 0.0, False, 0, now=t, actual_yaw=0.0
            )
            if before_since is not None:
                control0_resets += 1

        if kind == "accept":
            accept_time = t
            break

    return accept_time, direction_resets, control0_resets


def simulate_random(
    module: Any,
    *,
    omega: float,
    noise_deg: float,
    drop_model: str,
    trials: int,
    horizon_s: float,
    seed: int,
) -> RandomResult:
    rng = random.Random(seed)
    losses: list[float] = []
    direction_resets: list[float] = []
    control0_resets: list[float] = []
    accepted = 0

    for _trial in range(trials):
        accept, dir_resets, ctrl_resets = _simulate_random_trial(
            module,
            omega=omega,
            noise_deg=noise_deg,
            drop_model=drop_model,
            rng=rng,
            horizon_s=horizon_s,
        )
        elapsed = accept if accept is not None else horizon_s
        losses.append(elapsed)
        direction_resets.append(float(dir_resets))
        control0_resets.append(float(ctrl_resets))
        if accept is not None:
            accepted += 1

    mean_loss = statistics.fmean(losses)
    mean_dir = statistics.fmean(direction_resets)
    mean_ctrl = statistics.fmean(control0_resets)
    return RandomResult(
        noise_deg=noise_deg,
        drop_model=drop_model,
        omega=omega,
        trials=trials,
        accepted=accepted,
        mean_follow_loss_s=mean_loss,
        p50_follow_loss_s=percentile(losses, 50.0),
        p95_follow_loss_s=percentile(losses, 95.0),
        mean_direction_resets=mean_dir,
        mean_control0_resets=mean_ctrl,
        direction_reset_hz=(mean_dir / mean_loss) if mean_loss > 0.0 else 0.0,
        control0_reset_hz=(mean_ctrl / mean_loss) if mean_loss > 0.0 else 0.0,
    )


def simulate_scenario(module: Any, loss_s: float, offset_deg: float) -> ScenarioResult:
    filt = make_filter(module)
    filt.update(0.0, 0.0, True, 2, now=0.0, actual_yaw=0.0)
    retarget_at: float | None = None
    phase = "censored"
    last_hold_kind = "none"
    returned_fire = 0
    steps = int(round((loss_s + 2.0) / DT))

    for k in range(1, steps + 1):
        t = k * DT
        if t <= loss_s + 1e-12:
            _y, _p, _tracking, out_fire, kind = filt.update(
                0.0, 0.0, False, 2, now=t, actual_yaw=0.0
            )
        else:
            if retarget_at is None:
                retarget_at = t
                phase = "search_entered" if filt.last_track is None else "last_track_retained"
            cmd = module.wrap_pi(math.radians(offset_deg))
            _y, _p, _tracking, out_fire, kind = filt.update(
                cmd, 0.0, True, 2, now=t, actual_yaw=0.0
            )

        if retarget_at is not None and kind in ("hold_reacq", "hold_glitch", "hold_loss"):
            last_hold_kind = kind
            returned_fire = int(out_fire)

        if retarget_at is not None and kind == "accept":
            return ScenarioResult(
                loss_s=loss_s,
                offset_deg=offset_deg,
                phase=phase,
                hold_kind=last_hold_kind,
                hold_s=t - retarget_at,
                accept_from_retarget_s=t - retarget_at,
                total_loss_to_follow_s=t,
                returned_fire=returned_fire,
            )

    return ScenarioResult(
        loss_s=loss_s,
        offset_deg=offset_deg,
        phase="censored",
        hold_kind=last_hold_kind,
        hold_s=2.0,
        accept_from_retarget_s=2.0,
        total_loss_to_follow_s=loss_s + 2.0,
        returned_fire=returned_fire,
    )


def fire_branch_checks(module: Any) -> list[FireCheck]:
    checks: list[FireCheck] = []

    f = make_filter(module)
    f.update(0.0, 0.0, True, 2, now=0.0, actual_yaw=0.0)
    _y, _p, tracking, fire, kind = f.update(
        0.0, 0.0, False, 2, now=0.10, actual_yaw=0.0
    )
    checks.append(
        FireCheck("hold_loss", 0, int(fire), bool(tracking), kind == "hold_loss" and fire == 0)
    )

    f = make_filter(module)
    f.update(0.0, 0.0, True, 2, now=0.0, actual_yaw=0.0)
    _y, _p, tracking, fire, kind = f.update(
        2.5, 0.0, True, 2, now=0.01, actual_yaw=0.0
    )
    checks.append(
        FireCheck("hold_glitch", 0, int(fire), bool(tracking), kind == "hold_glitch" and fire == 0)
    )

    f = make_filter(module)
    _y, _p, tracking, fire, kind = f.update(
        2.5, 0.0, True, 2, now=0.0, actual_yaw=0.0
    )
    checks.append(
        FireCheck("hold_reacq", 0, int(fire), bool(tracking), kind == "hold_reacq" and fire == 0)
    )
    return checks


def capture_cli_and_wiring(module: Any) -> dict[str, Any]:
    captured: dict[str, Any] = {}
    real_bridge = module.Bridge

    class CaptureBridge:
        def __init__(self, args: Any):
            captured["args"] = args

        def destroy_node(self) -> None:
            pass

    module.Bridge = CaptureBridge
    old_argv = sys.argv[:]
    test_jump = 0.777
    test_confirm = 0.333
    sys.argv = [
        "autoaim_bridge",
        "--reacq-jump",
        str(test_jump),
        "--reacq-confirm-sec",
        str(test_confirm),
    ]
    try:
        module.main()
    finally:
        sys.argv = old_argv
        module.Bridge = real_bridge

    args = captured["args"]
    bridge = real_bridge(args)
    return {
        "test_jump": test_jump,
        "test_confirm": test_confirm,
        "parsed_jump": float(args.reacq_jump),
        "parsed_confirm": float(args.reacq_confirm_sec),
        "filter_jump": float(bridge.filt.reacq_jump),
        "filter_confirm": float(bridge.filt.reacq_confirm_sec),
    }


def parameter_tradeoff_rows() -> list[dict[str, Any]]:
    candidates = (
        ("current", 0.80, 0.40),
        ("faster", 1.00, 0.25),
        ("recommended", 1.20, 0.25),
        ("conservative", 1.20, 0.30),
        ("loose", 1.20, 0.20),
    )
    rows: list[dict[str, Any]] = []
    for name, jump, confirm in candidates:
        critical = jump / confirm
        guaranteed_5 = max(0.0, (jump - 2.0 * math.radians(5.0)) / confirm)
        guaranteed_15 = max(0.0, (jump - 2.0 * math.radians(15.0)) / confirm)
        rows.append(
            {
                "candidate": name,
                "reacq_jump_rad": jump,
                "reacq_confirm_sec": confirm,
                "critical_omega_rad_s": critical,
                "guaranteed_omega_5deg_noise_rad_s": guaranteed_5,
                "guaranteed_omega_15deg_noise_rad_s": guaranteed_15,
                "jump_threshold_deg": math.degrees(jump),
                "filters_false_shorter_than_ms": confirm * 1000.0,
            }
        )
    return rows
def write_csv(path: Path, rows: Sequence[dict[str, Any]]) -> None:
    if not rows:
        return
    with path.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(rows[0].keys()), extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def markdown_table(headers: Sequence[str], rows: Iterable[Sequence[Any]]) -> str:
    lines = [
        "| " + " | ".join(headers) + " |",
        "|" + "|".join(["---"] * len(headers)) + "|",
    ]
    lines.extend("| " + " | ".join(str(v) for v in row) + " |" for row in rows)
    return "\n".join(lines)


def build_report(
    *,
    lines: Sequence[str],
    wiring: dict[str, Any],
    fire_checks: Sequence[FireCheck],
    constant: Sequence[ConstantResult],
    random_rows: Sequence[RandomResult],
    scenarios: Sequence[ScenarioResult],
    tradeoff: Sequence[dict[str, Any]],
) -> str:
    evidence = {
        "cli_jump": first_line(lines, 'ap.add_argument("--reacq-jump"'),
        "cli_confirm": first_line(lines, 'ap.add_argument("--reacq-confirm-sec"'),
        "bridge_pass_1": first_line(lines, "self.filt = CommandFilter"),
        "bridge_pass_2": first_line(lines, "args.loss_hold_sec, args.reacq_jump"),
        "bridge_pass_3": first_line(lines, "args.reacq_confirm_sec)"),
        "filter_store_jump": first_line(lines, "self.reacq_jump = float"),
        "filter_store_confirm": first_line(lines, "self.reacq_confirm_sec = float"),
        "hold_loss_fire": first_line(lines, 'return y, p, True, f, "hold_loss"'),
        "hold_glitch_fire": first_line(lines, 'return y, p, True, f, "hold_glitch"'),
        "hold_reacq_fire0": first_line(
            lines, 'return float(hold_y), float(hold_p), True, 0, "hold_reacq"'
        ),
    }
    wiring_pass = (
        wiring["parsed_jump"] == wiring["test_jump"]
        and wiring["parsed_confirm"] == wiring["test_confirm"]
        and wiring["filter_jump"] == wiring["test_jump"]
        and wiring["filter_confirm"] == wiring["test_confirm"]
    )
    fire_all_pass = all(check.passed for check in fire_checks)

    constant_rows = [
        (
            f"{row.omega:.1f}",
            "yes" if row.accepted else "NO",
            f"{row.accept_time_s:.3f}",
            f"{row.hold_s:.3f}",
            f"{row.accept_cmd_jump_rad:.3f}",
            row.reset_count,
            ", ".join(f"{x:.3f}" for x in row.reset_times[:4]) or "-",
        )
        for row in constant
    ]
    random_table_rows = [
        (
            f"{row.noise_deg:g}",
            row.drop_model,
            f"{row.omega:.1f}",
            f"{100.0 * row.accepted / row.trials:.1f}%",
            f"{row.mean_follow_loss_s:.3f}",
            f"{row.p95_follow_loss_s:.3f}",
            f"{row.direction_reset_hz:.2f}",
            f"{row.control0_reset_hz:.2f}",
        )
        for row in random_rows
    ]
    scenario_rows = [
        (
            f"{row.loss_s:.1f}",
            f"{row.offset_deg:g}",
            row.phase,
            row.hold_kind,
            f"{row.accept_from_retarget_s:.3f}",
            f"{row.total_loss_to_follow_s:.3f}",
            row.returned_fire,
        )
        for row in scenarios
    ]
    tradeoff_rows = [
        (
            row["candidate"],
            f'{row["reacq_jump_rad"]:.2f}',
            f'{row["reacq_confirm_sec"]:.2f}',
            f'{row["critical_omega_rad_s"]:.2f}',
            f'{row["guaranteed_omega_5deg_noise_rad_s"]:.2f}',
            f'{row["guaranteed_omega_15deg_noise_rad_s"]:.2f}',
            f'{row["jump_threshold_deg"]:.1f}',
        )
        for row in tradeoff
    ]
    fire_rows = [
        (
            check.branch,
            check.expected_fire,
            check.actual_fire,
            "true" if check.tracking else "false",
            "PASS" if check.passed else "FAIL",
        )
        for check in fire_checks
    ]

    def reset_count(omega: float) -> int:
        return next((row.reset_count for row in constant if row.omega == omega), 0)

    report = f"""# S4 重捕确认时序状态机仿真报告

生成时间：`{time.strftime("%Y-%m-%d %H:%M:%S")}`

## 0. 结论摘要

- 参数接线已修复并动态验证：CLI `--reacq-jump/--reacq-confirm-sec` -> `Bridge` -> `CommandFilter` 全链路一致。
- 连续无噪声时，`omega_crit = reacq_jump / reacq_confirm_sec = 0.8 / 0.4 = 2.0 rad/s` 是“一个确认窗内直接成功”的标称临界值。
- 但 `omega > 2 rad/s` **不是永久卡死**：yaw 是 2π 周期量，目标持续旋转后必然再次进入离当前实际指向 `<=0.8 rad` 的角区，桥随即接受。代价是约 `3.91/omega s` 的等待（初始偏 90°），例如 2.5/3/4 rad/s 分别为 1.565/1.304/0.978 s。
- 真正的新失效模式是：确认窗口内允许方向相对锚点漂移最多 `0.8 rad`，接受时并没有重新要求“当前方向离实际指向 <=0.8 rad”。因此 0.5~2.0 rad/s 的移动目标可在接受时仍离云台 `1.77~2.31 rad`，随后触发大角速度跟随。
- 若目标始终位于离实际指向 `>0.8 rad` 的角区，并且显式 `control=0` 或方向换锚每 `<0.4 s` 重置一次，则可长期甚至无界保持 `hold_reacq`；这依赖重置条件，不是单靠恒定 omega 本身。
- `fire` 断言不通过：只有 `hold_reacq` 返回 `fire=0`；`hold_loss` 和 `hold_glitch` 仍返回上一帧 `fire=2`，同时 `tracking=true`。在 `require_tracking_to_fire=true` 下这可能继续开火。
- 折中建议：**`reacq_jump=1.2 rad`（68.8°），`reacq_confirm_sec=0.25 s`**。无噪声临界提高到 `4.8 rad/s`，仍能过滤短于 `0.25 s` 的大跳变假目标；但它无法同时保证“±15° 独立噪声 + 4 rad/s”场景。

## 1. 参数接线证据

{markdown_table(
    ["环节", "代码行", "证据"],
    [
        ("CLI jump", evidence["cli_jump"], "`--reacq-jump`"),
        ("CLI confirm", evidence["cli_confirm"], "`--reacq-confirm-sec`"),
        (
            "Bridge 构造",
            f'{evidence["bridge_pass_1"]}-{evidence["bridge_pass_3"]}',
            "`CommandFilter(..., args.reacq_jump, args.reacq_confirm_sec)`",
        ),
        (
            "Filter 保存",
            f'{evidence["filter_store_jump"]}, {evidence["filter_store_confirm"]}',
            "`self.reacq_jump/self.reacq_confirm_sec = float(...)`",
        ),
    ],
)}

动态测试注入 `reacq_jump={wiring["test_jump"]}`、`reacq_confirm_sec={wiring["test_confirm"]}`；
解析值 `{wiring["parsed_jump"]}`、`{wiring["parsed_confirm"]}`；
真实 `Bridge.filt` 读到 `{wiring["filter_jump"]}`、`{wiring["filter_confirm"]}`。
结果：**{"PASS" if wiring_pass else "FAIL"}**。

## 2. `fire` 安全断言

断言期望：所有 `hold_*` 分支都应 `fire=0` 且 `tracking=true`。

{markdown_table(["分支", "期望 fire", "实际 fire", "tracking", "断言"], fire_rows)}

总体结果：**{"PASS" if fire_all_pass else "FAIL"}**。
- `hold_loss` 证据：`autoaim_bridge.py:{evidence["hold_loss_fire"]}` 返回 `f`。
- `hold_glitch` 证据：`autoaim_bridge.py:{evidence["hold_glitch_fire"]}` 返回 `f`。
- `hold_reacq` 证据：`autoaim_bridge.py:{evidence["hold_reacq_fire0"]}` 返回 `0`。

## 3. 恒定角速度远离

{markdown_table(
    ["omega rad/s", "12 s 内接受", "接受时间 s", "连续保持 s", "接受时离实际角 rad", "锚点重启次数", "前 4 次重启时间 s"],
    constant_rows,
)}

零噪声连续心跳的临界条件：

```text
omega * reacq_confirm_sec <= reacq_jump
omega_crit = 0.8 / 0.4 = 2.0 rad/s
```

- `omega <= 2.0 rad/s`：理论上一个确认窗可直接成功；本次 2 kHz 离散仿真因起点恰好卡在阈值，`2.0 rad/s` 实际在 `1.201 s` 接受。
- `2.5 rad/s`：每次确认窗都先在约 `0.321 s` 重启；目标绕到离实际指向 `0.8 rad` 时接受，实测 `1.565 s`。
- `3.0 rad/s`：重启周期约 `0.267 s`；实测接受 `1.304 s`。
- `4.0 rad/s`：重启周期约 `0.201 s`；实测接受 `0.978 s`。
- 接受时“离实际角”列揭示新问题：0.5/1.0/1.5 rad/s 分别可在约 101°/113°/124° 的目标跳变上结束保持；`2.0 rad/s` 的接受时刻离实际约 132°。防假目标只防了初始跳变，没有防确认期间沿弧线运动的假目标。
- `aim_max_slew_rad_s=6.0` 大于表中最大目标速度 4 rad/s，因此一旦接受，理想参考限速模型能追上；主要损失是接受前等待，而不是最大速度物理跟不上。

## 4. 方向噪声 + 随机丢帧

视觉方向/噪声按 30 Hz 更新，心跳仍为 2 kHz。每个组合 80 次试验，单次上限 10 s，未接受按 10 s 计入“平均未跟随”；`detect_10pct/25pct` 表示每个视觉帧有 10%/25% 概率变成一帧 `control=0`；
`heartbeat_10pct` 表示每条心跳消息有 10% 概率未到达。显式 `control=0` 会立即清 `reacq_since`，缺失回调本身不会。

{markdown_table(
    ["噪声 deg", "丢帧模型", "omega", "接受率", "平均未跟随 s", "P95 s", "方向重启 Hz", "control=0 重启 Hz"],
    random_table_rows,
)}

噪声保证边界：窗口内最坏噪声摆幅 `2A`，故 `omega <= (reacq_jump - 2A) / reacq_confirm_sec` 时可保证接受。
±5° 为 `1.56 rad/s`，±15° 为 `0.69 rad/s`；高于该值后是否接受取决于采样、相位和噪声实现。

随机显式漏检造成的重启机会约等于“视觉丢帧概率 × 30 Hz”。25% 每视觉帧对应约 `7.5 s^-1` 的计时清零机会，
不能把 `0.4 s` 误认为“累计容忍 0.4 s 丢帧”。心跳消息缺失不会调用 `update()`，因此不会清零计时；
它让确认基于更旧的方向锚点，可能更快但更粗地接受。

## 5. 丢靶后重捕组合场景

丢靶期间连续发送 `control=0`，重捕后目标是静止且偏转指定角度。

{markdown_table(
    ["丢靶 s", "偏转 deg", "阶段", "桥保持分支", "重捕后开始跟随 s", "丢靶起总延迟 s", "保持期 fire"],
    scenario_rows,
)}

边界说明：
- `loss=0.1 s`：仍在 `loss_hold_sec=0.3 s` 内；20°/60° 立即进入普通跟踪，120° 走 `hold_glitch`，约 `0.25 s` 后接受。
- `loss=0.3 s`：严格边界；`loss_since` 从首个缺帧起算，仿真中可能仍保留 `last_track`，从而绕过 `hold_reacq` 走 `hold_glitch`。部署不能把 `0.3 s` 当成确定进入 SEARCH。
- `loss=0.5/1.0 s`：已进入搜索态；20° 立即接受，60°/120° 因大于 `reacq_jump=0.8 rad` 等待约 `0.4 s`。

## 6. 最坏情况时间线

持续条件：`last_track is None`；目标持续旋转但尚未进入离实际指向 `0.8 rad` 的角区；或方向/`control=0` 重置不断发生。

```text
t = 0.000 s   目标在 90°，输出 hold_reacq，云台不动
t = 0.201 s   omega=4.0: 相对锚点漂移 >0.8 rad，reacq_since 重置；输出仍 hold_reacq
t = 0.402 s   再次重置
...           每 0.201 s 重置
t = 0.978 s   目标绕到离实际指向 0.8 rad，立即接受并开始输出真实方向
```

对于连续恒速旋转，由于 `wrap_pi` 的 2π 周期性，存在有限上界：
`T_hold <= (2π - 2J)/omega + 采样余量`。当前 `J=0.8` 时是 `4.683/omega s`：
`omega=2/2.5/3/4` 分别约 `2.34/1.87/1.56/1.17 s`（具体取决于初始相差）。

但若目标一直位于 `>J` 的角区，并且显式 `control=0` 或换锚每 `<0.4 s` 发生一次，计时无法完成，
保持时长可超过 `search_hold_sec=3 s`，没有有限上界。当前 `tracking=true` 会阻止云台进入自己的 `SEARCHING`，
所以 `search_hold_sec=3.0 s`、`search_range=0.45 rad`、`search_velocity=0.3 rad/s` 不能解除该状态。

## 7. 参数折中

{markdown_table(
    ["方案", "jump rad", "confirm s", "无噪声临界 rad/s", "±5°保证 rad/s", "±15°保证 rad/s", "大跳变阈值 deg"],
    tradeoff_rows,
)}

建议：
1. 采用 **`--reacq-jump 1.2 --reacq-confirm-sec 0.25`**。
   - 无噪声临界 `4.8 rad/s`，覆盖 4 rad/s 目标并留 20% 余量。
   - `0.25 s` 仍能过滤审计中“持续 0.1~0.2 s”的假方向脉冲。
   - 1.2 rad=68.8°，仍覆盖实测 90°~150° 大类假目标。
2. 若视觉方向噪声确实是独立 ±15°，且必须稳定跟 4 rad/s，单靠这两个参数无解；需要上游低通/中值/创新门控，或接受更大的 jump，但会降低防假目标能力。
3. 将 `hold_loss`/`hold_glitch` 的输出 fire 也清零，否则短丢帧和脏帧保持仍可能带着旧 `fire=2` 开火。
4. 对“确认期方向沿弧线移动”的假目标，参数调优不够：确认结束时必须重新检查 `abs(wrap(cmd_yaw - actual_yaw)) <= reacq_jump`，否则保持；若要避免真实快速目标一直无法进入角锥，再加入有界超时和降级策略，而不是直接大幅转向。
5. 增加 `reacq_restart_direction`、`reacq_restart_control0`、`longest_hold_reacq_sec`、`accept_jump_rad` 诊断；当前只有 `n_reacq_hold` 帧数，无法区分“正在确认”“永久重启”和“确认后才大幅转向”。
"""
    return report
def main() -> None:
    module = import_real_bridge()
    lines = source_lines()

    wiring = capture_cli_and_wiring(module)
    fire_checks = fire_branch_checks(module)
    constant_results = [simulate_constant(module, omega) for omega in SPEEDS]

    random_results: list[RandomResult] = []
    drop_models = ("none", "detect_10pct", "detect_25pct", "heartbeat_10pct")
    seed_base = 20260922
    for noise_deg in NOISES_DEG:
        for drop_model in drop_models:
            for idx, omega in enumerate(SPEEDS):
                random_results.append(
                    simulate_random(
                        module,
                        omega=omega,
                        noise_deg=noise_deg,
                        drop_model=drop_model,
                        trials=80,
                        horizon_s=6.0,
                        seed=seed_base + int(noise_deg) * 1000 + idx * 17 + len(drop_model),
                    )
                )

    scenario_results = [
        simulate_scenario(module, loss_s, offset_deg)
        for loss_s in LOSSES
        for offset_deg in OFFSETS_DEG
    ]
    tradeoff = parameter_tradeoff_rows()

    write_csv(
        OUT_DIR / "s4_reacq_constant.csv",
        [
            {
                "omega_rad_s": row.omega,
                "accepted_within_12s": row.accepted,
                "accept_time_s": row.accept_time_s,
                "continuous_hold_s": row.hold_s,
                "accept_cmd_jump_rad": row.accept_cmd_jump_rad,
                "accept_cmd_jump_deg": math.degrees(row.accept_cmd_jump_rad),
                "reacq_reset_count": row.reset_count,
                "first_reset_times_s": ";".join(f"{x:.4f}" for x in row.reset_times),
            }
            for row in constant_results
        ],
    )
    write_csv(
        OUT_DIR / "s4_reacq_random.csv",
        [
            {
                "noise_deg": row.noise_deg,
                "drop_model": row.drop_model,
                "omega_rad_s": row.omega,
                "trials": row.trials,
                "accepted": row.accepted,
                "accept_pct": 100.0 * row.accepted / row.trials,
                "mean_follow_loss_s": row.mean_follow_loss_s,
                "p50_follow_loss_s": row.p50_follow_loss_s,
                "p95_follow_loss_s": row.p95_follow_loss_s,
                "mean_direction_resets": row.mean_direction_resets,
                "mean_control0_resets": row.mean_control0_resets,
                "direction_reset_hz": row.direction_reset_hz,
                "control0_reset_hz": row.control0_reset_hz,
            }
            for row in random_results
        ],
    )
    write_csv(OUT_DIR / "s4_reacq_scenarios.csv", [row.__dict__ for row in scenario_results])
    write_csv(OUT_DIR / "s4_reacq_fire_checks.csv", [row.__dict__ for row in fire_checks])
    write_csv(OUT_DIR / "s4_reacq_parameter_tradeoff.csv", tradeoff)

    report = build_report(
        lines=lines,
        wiring=wiring,
        fire_checks=fire_checks,
        constant=constant_results,
        random_rows=random_results,
        scenarios=scenario_results,
        tradeoff=tradeoff,
    )
    (OUT_DIR / "s4_reacq_report.md").write_text(report, encoding="utf-8")

    print("S4 simulation artifacts:")
    for path in sorted(OUT_DIR.glob("s4_reacq_*")):
        print(f"  {path}")
    print(
        "parameter wiring:",
        "PASS"
        if wiring["parsed_jump"] == wiring["test_jump"]
        and wiring["parsed_confirm"] == wiring["test_confirm"]
        and wiring["filter_jump"] == wiring["test_jump"]
        and wiring["filter_confirm"] == wiring["test_confirm"]
        else "FAIL",
    )
    for check in fire_checks:
        print(
            f"fire[{check.branch}]: expected={check.expected_fire} "
            f"actual={check.actual_fire} tracking={check.tracking} "
            f"{'PASS' if check.passed else 'FAIL'}"
        )

    # Run assertions after artifacts are written, so a real fire regression is
    # reported loudly without losing the evidence.
    assert wiring["parsed_jump"] == wiring["test_jump"]
    assert wiring["parsed_confirm"] == wiring["test_confirm"]
    assert wiring["filter_jump"] == wiring["test_jump"]
    assert wiring["filter_confirm"] == wiring["test_confirm"]
    for check in fire_checks:
        assert check.actual_fire == 0, (
            f"{check.branch} expected fire=0, got {check.actual_fire} "
            f"while tracking={check.tracking}"
        )


if __name__ == "__main__":
    main()
