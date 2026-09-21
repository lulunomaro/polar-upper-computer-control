#!/usr/bin/env python3
"""Shared safety and coordinate helpers for sentry bench scripts.

Coordinate contract used by every gimbal bench tool in this package:

* ``imu_*_raw`` columns are the raw BMI088/EKF angles from ``/sentry/attitude``.
* ``ctrl_*`` columns are the controller's control-loop angles from
  ``/sentry/gimbal/state``.  For angle loops these are
  ``raw_imu - imu_zero`` where ``imu_zero`` is latched during INIT.
* ``motor_*`` columns are GM6020 encoder values.  They are a different
  coordinate system and must never be compared directly against a raw IMU
  angle.  ``motor_*`` may only be compared against a motor-angle target after
  applying ``wrap_pi``.

The 2026-09-21 bench incident was caused by mixing ``attitude.pitch`` with
the control-coordinate reference used by ``LoopSignal``.  The helpers below
make the units/coordinate explicit and keep unsafe parameter restores
best-effort even when the controller is temporarily missing.
"""
from __future__ import annotations

import math
import re
import statistics
import subprocess
import time
from numbers import Real
from typing import Callable, Iterable, Optional

CTRL = "/gimbal_controller"
TORQUE_PER_RAW = 7.41e-5  # GM6020 output-side N*m per raw current count


def is_finite(value: object) -> bool:
    """Return True only for finite real numbers (bool is not a number here)."""
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(float(value))


def require_finite(name: str, value: object, *, lo: Optional[float] = None,
                   hi: Optional[float] = None, allow_zero: bool = True) -> float:
    """Validate one command-line / telemetry scalar and return it as float."""
    if not is_finite(value):
        raise ValueError(f"{name} must be a finite number, got {value!r}")
    x = float(value)
    if lo is not None and x < lo:
        raise ValueError(f"{name}={x} is below minimum {lo}")
    if hi is not None and x > hi:
        raise ValueError(f"{name}={x} is above maximum {hi}")
    if not allow_zero and x == 0.0:
        raise ValueError(f"{name} must be non-zero")
    return x


def wrap_pi(angle: float) -> float:
    """Wrap a finite angle to [-pi, pi).

    Non-finite input is a programming/telemetry error.  Returning NaN here
    would silently defeat guards such as ``abs(err) < tolerance``.
    """
    a = require_finite("angle", angle)
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def finite_values(values: Iterable[float]) -> list[float]:
    """Drop NaN/Inf values before aggregate statistics."""
    return [float(v) for v in values if is_finite(v)]


def safe_fmean(values: Iterable[float], default: float = float("nan")) -> float:
    vals = finite_values(values)
    return statistics.fmean(vals) if vals else default


def safe_max_abs(values: Iterable[float], default: float = float("nan")) -> float:
    vals = finite_values(values)
    return max(abs(v) for v in vals) if vals else default


def safe_max(values: Iterable[float], default: float = float("nan")) -> float:
    vals = finite_values(values)
    return max(vals) if vals else default


def safe_min(values: Iterable[float], default: float = float("nan")) -> float:
    vals = finite_values(values)
    return min(vals) if vals else default


def _param_text(value: object) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if not is_finite(value):
        raise ValueError(f"parameter value must be finite, got {value!r}")
    return str(value)


def set_param(name: str, value: object, *, target: str = CTRL, tries: int = 8,
              timeout: float = 5.0, retry_delay: float = 0.5,
              quiet: bool = False) -> None:
    """Set one remote parameter, retrying the ROS graph startup race.

    ``ros2 param set`` can legitimately fail with "Node not found" for a few
    seconds while gimbal_controller is still starting.  It can also raise a
    subprocess timeout.  Both cases are retried instead of crashing the bench
    script before its finally block can disarm the controller.
    """
    text = _param_text(value)
    last = "unknown error"
    for attempt in range(max(1, int(tries))):
        try:
            result = subprocess.run(
                ["ros2", "param", "set", target, name, text],
                capture_output=True, text=True, timeout=timeout)
        except (subprocess.TimeoutExpired, FileNotFoundError, OSError) as exc:
            last = f"{type(exc).__name__}: {exc}"
        else:
            if result.returncode == 0:
                if not quiet:
                    print(f"[param] {name}={value}", flush=True)
                return
            last = ((result.stderr or "") + " " + (result.stdout or "")).strip() or "non-zero exit"
        if attempt + 1 < max(1, int(tries)):
            time.sleep(retry_delay)
    raise RuntimeError(f"param set {name}={value} failed after retries: {last}")


def get_param(name: str, *, target: str = CTRL, timeout: float = 5.0):
    """Best-effort ``ros2 param get`` used only for safe restore snapshots."""
    try:
        result = subprocess.run(
            ["ros2", "param", "get", target, name],
            capture_output=True, text=True, timeout=timeout)
    except (subprocess.TimeoutExpired, FileNotFoundError, OSError):
        return None
    if result.returncode != 0:
        return None
    match = re.search(r":\s*(.+?)\s*$", result.stdout or "")
    if not match:
        return None
    value = match.group(1).strip()
    low = value.lower()
    if low in {"true", "false"}:
        return low == "true"
    try:
        if any(ch in value for ch in ".eE"):
            return float(value)
        return int(value)
    except ValueError:
        return value


def snapshot_params(names: Iterable[str], *, target: str = CTRL) -> dict[str, object]:
    """Best-effort snapshot of numeric/bool parameters before a bench run."""
    out: dict[str, object] = {}
    for name in names:
        value = get_param(name, target=target)
        if value is not None:
            out[name] = value
    return out


def restore_params(snapshot: dict[str, object], *, target: str = CTRL,
                   tries: int = 4) -> bool:
    """Restore a snapshot, continuing after individual failures."""
    ok = True
    for name, value in snapshot.items():
        if value is None:
            continue
        if not (isinstance(value, bool) or is_finite(value)):
            continue
        try:
            set_param(name, value, target=target, tries=tries, quiet=True)
        except Exception as exc:  # noqa: BLE001
            ok = False
            print(f"[warn] restore {name}={value} failed: {exc}", flush=True)
    return ok

def restore_safe_params(*, target: str = CTRL, tries: int = 4) -> bool:
    """Force the controller back to the default no-output state.

    This is deliberately unconditional: a set_param may have applied remotely
    and then timed out locally, so an ``enabled`` flag alone is not enough to
    guarantee that output was disabled.
    """
    ok = True
    for name, value in (
        ("enable_output", False),
        ("bench_no_rc", False),
        ("require_arm_cycle", True),
    ):
        try:
            set_param(name, value, target=target, tries=tries, quiet=True)
        except Exception as exc:  # noqa: BLE001 - cleanup must continue
            ok = False
            print(f"[warn] safe restore {name}={value} failed: {exc}", flush=True)
    return ok


def wait_for(predicate: Callable[[], bool], timeout: float, label: str,
             spin: Optional[Callable[[float], None]] = None) -> bool:
    """Wait for a predicate with a finite, positive timeout."""
    timeout = require_finite("timeout", timeout, lo=0.0, allow_zero=False)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if spin is not None:
            spin(0.01)
        if predicate():
            return True
    raise RuntimeError(f"timeout waiting for {label} ({timeout:.1f}s)")


def summarize_sign_changes(values: Iterable[float], deadband: float = 0.02) -> int:
    """Count meaningful velocity direction reversals in a finite sample list."""
    vals = finite_values(values)
    signs = [1 if v > deadband else (-1 if v < -deadband else 0) for v in vals]
    return sum(1 for a, b in zip(signs, signs[1:]) if a and b and a != b)
