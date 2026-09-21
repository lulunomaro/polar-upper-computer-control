#!/usr/bin/env python3
"""sentry-tune: PID excitation, recording, metrics and autotuning.

Safety changes from the 2026-09-21 bench session
------------------------------------------------
* ``gimbal_*`` loops are treated as a special safety domain: torque slew and
  reference slew are bounded before the first probe, and restored afterwards.
* The old implementation waited for a LoopResponse before injecting anything,
  but the controller only publishes LoopResponse while an injection is
  active.  That was a deadlock.  ``wait_for_loop`` now probes with a bounded,
  zero-valued enable signal (never a bare full-amplitude step), then waits for
  the response.
* Step tests use a finite ramp.  Square/chirp tests can be slope-limited with
  ``--slew-rate``.
* Autotune restores the original gains unless ``--apply`` is given.
"""
from __future__ import annotations

import argparse
import csv
import itertools
import math
import statistics
import sys
import time
from dataclasses import dataclass
from typing import Callable, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.parameter import Parameter

from sentry_msgs.msg import GimbalState, LoopResponse, LoopSignal

try:
    from sentry_tuner.bench_common import (
        get_param, is_finite, require_finite, restore_safe_params, safe_fmean, set_param,
    )
except ImportError:
    from bench_common import (  # type: ignore
        get_param, is_finite, require_finite, restore_safe_params, safe_fmean, set_param,
    )


def _finite_or_none(value: object) -> Optional[float]:
    return float(value) if is_finite(value) else None


# =============================================================================
#  Data model
# =============================================================================
@dataclass
class Sample:
    t: float
    setpoint: float
    feedback: float
    output: float
    error: float


@dataclass
class Metrics:
    rms_error: float = float("nan")
    max_overshoot_pct: float = float("nan")
    rise_time: float = float("nan")
    settling_time: float = float("nan")
    steady_error: float = float("nan")
    oscillation: float = float("nan")
    samples: int = 0

    def __str__(self):
        return (f"n={self.samples}  RMSE={self.rms_error:.3f}  "
                f"overshoot={self.max_overshoot_pct:.1f}%  "
                f"rise={self.rise_time * 1000:.0f}ms  "
                f"settle={self.settling_time * 1000:.0f}ms  "
                f"steady={self.steady_error:.3f}  "
                f"osc={self.oscillation:.3f}")


@dataclass
class Trial:
    kp: float
    ki: float
    kd: float
    cost: float
    metrics: Metrics


class TunerNode(Node):
    def __init__(self, name="sentry_tuner"):
        super().__init__(name)
        self._samples: list[Sample] = []
        self._param_clients: dict = {}
        self._recording = False
        self._t0 = 0.0
        self._last: LoopResponse | None = None
        self.gimbal_state: GimbalState | None = None
        self._pub = self.create_publisher(LoopSignal, "/sentry/test/loop_signal", 10)
        self._sub = self.create_subscription(
            LoopResponse, "/sentry/test/loop_response", self._on_response,
            QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT))
        self._gimbal_sub = self.create_subscription(
            GimbalState, "/sentry/gimbal/state", self._on_gimbal_state,
            qos_profile_sensor_data)

    def _on_gimbal_state(self, msg: GimbalState):
        self.gimbal_state = msg

    def probe_value_for(self, loop: str, requested: float = 0.0) -> float:
        """Use the current controller reference for gimbal angle probes."""
        requested = require_finite("probe value", requested)
        if self.gimbal_state is not None and str(loop).startswith("gimbal_"):
            if loop == "gimbal_yaw_angle" and is_finite(self.gimbal_state.ref_yaw):
                return float(self.gimbal_state.ref_yaw)
            if loop == "gimbal_pitch_angle" and is_finite(self.gimbal_state.ref_pitch):
                return float(self.gimbal_state.ref_pitch)
        return requested

    def baseline_for(self, loop: str, fallback: float = 0.0) -> float:
        """Absolute baseline for a relative excitation."""
        fallback = require_finite("baseline fallback", fallback)
        if self._last is not None and self._last.loop == loop and is_finite(self._last.setpoint):
            return float(self._last.setpoint)
        return fallback
    def _on_response(self, msg: LoopResponse):
        self._last = msg
        if not self._recording:
            return
        values = (msg.setpoint, msg.feedback, msg.output, msg.error)
        if not all(is_finite(v) for v in values):
            return
        stamp = msg.header.stamp
        t_ros = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        if not is_finite(t_ros) or t_ros <= 0.0:
            t_ros = self.get_clock().now().nanoseconds * 1e-9
        self._samples.append(Sample(t=t_ros - self._t0, setpoint=float(msg.setpoint),
                                    feedback=float(msg.feedback), output=float(msg.output),
                                    error=float(msg.error)))

    def inject(self, loop: str, value: float, enable: bool = True):
        if enable:
            value = require_finite("injection value", value)
        m = LoopSignal()
        m.header.stamp = self.get_clock().now().to_msg()
        m.loop = str(loop)
        m.signal = float(value) if enable else 0.0
        m.enable = bool(enable)
        self._pub.publish(m)

    def stop_injection(self):
        # Empty loop name is the controller's explicit "inactive" signal.
        for _ in range(5):
            if not rclpy.ok():
                return
            self.inject("", 0.0, enable=False)
            self._spin(0.02)

    def _spin(self, duration: float):
        duration = max(0.0, float(duration))
        end = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.005)

    def wait_for_loop(self, loop: str, timeout: float = 5.0,
                      probe_sec: float = 0.25, probe_value: float = 0.0) -> bool:
        """Wait for loop telemetry, probing if necessary.

        LoopTester only publishes while an injection is active, so a pure
        "wait for data first" loop can never succeed.  The probe is explicit,
        short, finite and always followed by stop_injection.
        """
        timeout = require_finite("timeout", timeout, lo=0.0, allow_zero=False)
        probe_sec = require_finite("probe_sec", probe_sec, lo=0.0, hi=2.0)
        probe_value = require_finite("probe_value", probe_value)
        deadline = time.monotonic() + timeout
        # Give an already-running injector a short grace period, but do not
        # burn the entire timeout before probing: LoopTester is silent until
        # it receives an enable signal.
        grace_end = min(deadline, time.monotonic() + 0.5)
        while time.monotonic() < grace_end:
            self._spin(0.05)
            if self._last is not None and self._last.loop == loop:
                return True

        print(f"[probe] {loop}: no existing telemetry; bounded zero-magnitude probe", flush=True)
        end = time.monotonic() + probe_sec
        while rclpy.ok() and time.monotonic() < end:
            self.inject(loop, probe_value, enable=True)
            self._spin(0.005)
        self.stop_injection()
        while time.monotonic() < deadline:
            self._spin(0.05)
            if self._last is not None and self._last.loop == loop:
                return True
        return False

    def run(self, loop: str, signal_fn: Callable[[float], float],
            duration: float, settle: float = 0.3) -> list[Sample]:
        if str(loop).startswith("gimbal_"):
            if self.gimbal_state is None or not self.gimbal_state.output_active:
                raise RuntimeError(
                    "gimbal output_active is false; arm/enable output before tuning")
        duration = require_finite("duration", duration, lo=0.01, hi=600.0)
        settle = require_finite("settle", settle, lo=0.0, hi=10.0)
        start_value = require_finite("signal_fn(0)", signal_fn(0.0))
        self._samples = []
        self._recording = False
        self.inject(loop, start_value, enable=True)
        self._spin(settle)
        self._t0 = self.get_clock().now().nanoseconds * 1e-9
        self._recording = True
        t_start = time.monotonic()
        try:
            while rclpy.ok():
                t = time.monotonic() - t_start
                if t >= duration:
                    break
                if str(loop).startswith("gimbal_") and (
                        self.gimbal_state is None or not self.gimbal_state.output_active):
                    print("[abort] gimbal output_active became false; stopping injection", flush=True)
                    break
                self.inject(loop, require_finite("signal_fn(t)", signal_fn(t)), enable=True)
                self._spin(0.004)
        finally:
            self._recording = False
            self.stop_injection()
        return self._samples


# =============================================================================
#  Metrics and CSV
# =============================================================================
def compute_metrics(samples: list[Sample], step_at: float = 0.0) -> Metrics:
    m = Metrics()
    clean = [s for s in samples if all(is_finite(v) for v in
             (s.t, s.setpoint, s.feedback, s.output, s.error))]
    if len(clean) < 10:
        return m
    m.samples = len(clean)
    post = [s for s in clean if s.t >= step_at]
    if len(post) < 5:
        return m

    target = post[-1].setpoint
    start_fb = post[0].feedback
    delta = target - start_fb
    if abs(delta) < 1e-9:
        tail = [s.feedback for s in post[-max(3, len(post) // 4):]]
        m.steady_error = 0.0
        m.oscillation = statistics.pstdev(tail) if len(tail) > 1 else 0.0
        return m

    m.rms_error = math.sqrt(sum(s.error ** 2 for s in post) / len(post))
    m.steady_error = target - post[-1].feedback
    peak = max(s.feedback for s in post) if delta > 0 else min(s.feedback for s in post)
    overshoot = (peak - target) if delta > 0 else (target - peak)
    m.max_overshoot_pct = max(0.0, overshoot / abs(delta) * 100.0)

    lo = start_fb + 0.1 * delta
    hi = start_fb + 0.9 * delta
    t_lo = t_hi = None
    for s in post:
        if t_lo is None and ((delta > 0 and s.feedback >= lo) or (delta < 0 and s.feedback <= lo)):
            t_lo = s.t
        if t_hi is None and ((delta > 0 and s.feedback >= hi) or (delta < 0 and s.feedback <= hi)):
            t_hi = s.t
            break
    if t_lo is not None and t_hi is not None:
        m.rise_time = t_hi - t_lo

    tol = 0.02 * abs(delta)
    inside_since = None
    for s in post:
        if abs(s.feedback - target) <= tol:
            if inside_since is None:
                inside_since = s.t
        else:
            inside_since = None
    if inside_since is not None:
        m.settling_time = inside_since - post[0].t

    tail_start = post[int(len(post) * 0.8)].t
    tail = [s.feedback for s in post if s.t >= tail_start]
    if len(tail) > 1:
        m.oscillation = statistics.pstdev(tail)
    elif tail:
        m.oscillation = 0.0
    return m


def load_csv(path: str) -> list[Sample]:
    out: list[Sample] = []
    with open(path, newline="", encoding="utf-8") as f:
        for row in csv.reader(f):
            if not row or (row[0].lstrip().startswith("#")) or row[0] == "t":
                continue
            try:
                out.append(Sample(t=float(row[0]), setpoint=float(row[1]),
                                  feedback=float(row[2]), output=float(row[3]),
                                  error=float(row[4])))
            except (ValueError, IndexError) as exc:
                raise ValueError(f"invalid CSV row in {path}: {row!r}") from exc
    return out


def save_csv(path: str, samples: list[Sample], meta: dict | None = None):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t", "setpoint", "feedback", "output", "error"])
        if meta:
            for k, v in meta.items():
                w.writerow([f"# {k}", v])
        for s in samples:
            if not all(is_finite(v) for v in (s.t, s.setpoint, s.feedback, s.output, s.error)):
                continue
            w.writerow([f"{s.t:.6f}", f"{s.setpoint:.6f}", f"{s.feedback:.6f}",
                        f"{s.output:.2f}", f"{s.error:.6f}"])


# =============================================================================
#  Signal generators
# =============================================================================
def make_step(amp: float, t_step: float = 0.3, ramp_sec: float = 0.2, baseline: float = 0.0):
    amp = require_finite("amp", amp)
    t_step = require_finite("t_step", t_step, lo=0.0)
    ramp_sec = require_finite("ramp_sec", ramp_sec, lo=0.0)
    baseline = require_finite("baseline", baseline)
    def fn(t):
        if t < t_step:
            return baseline
        if ramp_sec <= 0.0:
            return baseline + amp
        frac = min(1.0, (t - t_step) / ramp_sec)
        return baseline + amp * frac
    return fn


def make_square(amp: float, freq: float, baseline: float = 0.0):
    amp = require_finite("amp", amp)
    freq = require_finite("freq", freq, lo=0.0, allow_zero=False)
    baseline = require_finite("baseline", baseline)
    period = 1.0 / freq
    def fn(t):
        return baseline + amp if (t % period) < period / 2 else baseline - amp
    return fn


def make_chirp(amp: float, f0: float, f1: float, duration: float, baseline: float = 0.0):
    amp = require_finite("amp", amp)
    f0 = require_finite("f0", f0, lo=0.0)
    f1 = require_finite("f1", f1, lo=0.0)
    duration = require_finite("duration", duration, lo=0.0, allow_zero=False)
    baseline = require_finite("baseline", baseline)
    def fn(t):
        if t >= duration:
            return baseline
        phase = 2 * math.pi * (f0 * t + (f1 - f0) / (2 * duration) * t * t)
        return baseline + amp * math.sin(phase)
    return fn


def limit_slew(fn: Callable[[float], float], max_rate: float):
    """Return a signal function whose value changes by at most max_rate*dt."""
    max_rate = require_finite("max_rate", max_rate, lo=0.0)
    if max_rate <= 0.0:
        return fn
    last_t = 0.0
    last_v = require_finite("signal_fn(0)", fn(0.0))
    def wrapped(t):
        nonlocal last_t, last_v
        target = require_finite("signal_fn(t)", fn(t))
        dt = max(0.0, t - last_t)
        delta = max(-max_rate * dt, min(max_rate * dt, target - last_v))
        last_v += delta
        last_t = t
        return last_v
    return wrapped


def cost_of(m: Metrics, w_overshoot=1.0, w_rise=1.0, w_steady=2.0,
            w_osc=3.0, target_overshoot=15.0) -> float:
    if math.isnan(m.rms_error):
        return float("inf")
    c = w_rise * (m.rise_time if not math.isnan(m.rise_time) else 1.0)
    c += w_steady * abs(m.steady_error)
    c += w_osc * (m.oscillation if not math.isnan(m.oscillation) else 0.0)
    overshoot = m.max_overshoot_pct if not math.isnan(m.max_overshoot_pct) else 0.0
    c += w_overshoot * max(0.0, overshoot - target_overshoot) / 100.0
    return c


# =============================================================================
#  Remote parameters and gimbal-specific safety
# =============================================================================
def _wait_for_service(node: Node, cli, timeout: float) -> bool:
    timeout = require_finite("service timeout", timeout, lo=0.0, allow_zero=False)
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cli.service_is_ready():
            return True
        rclpy.spin_once(node, timeout_sec=0.05)
    return cli.service_is_ready()


def set_gains(node: Node, target_node: str, prefix: str, kp, ki, kd) -> bool:
    from rcl_interfaces.srv import SetParameters
    if not target_node.startswith("/"):
        target_node = "/" + target_node
    svc_name = f"{target_node}/set_parameters"
    cli = node._param_clients.get(svc_name)
    if cli is None:
        cli = node.create_client(SetParameters, svc_name)
        node._param_clients[svc_name] = cli
    if not _wait_for_service(node, cli, timeout=3.0):
        print(f"  ! service not found: {svc_name}")
        return False
    req = SetParameters.Request()
    req.parameters = [
        Parameter(f"{prefix}_kp", value=float(kp)).to_parameter_msg(),
        Parameter(f"{prefix}_ki", value=float(ki)).to_parameter_msg(),
        Parameter(f"{prefix}_kd", value=float(kd)).to_parameter_msg(),
    ]
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
    if not fut.done() or fut.result() is None:
        print("  ! parameter set timed out")
        return False
    results = fut.result().results
    ok = all(r.successful for r in results)
    if not ok:
        for r in results:
            if not r.successful:
                print(f"  ! parameter rejected: {r.reason}")
    return ok


def get_gains(node_name: str, prefix: str) -> dict[str, float]:
    out = {}
    for suffix in ("kp", "ki", "kd"):
        value = get_param(f"{prefix}_{suffix}", target=node_name)
        if is_finite(value):
            out[suffix] = float(value)
    return out if len(out) == 3 else {}


def restore_gains(node: Node, target_node: str, prefix: str, gains: dict[str, float]) -> bool:
    if len(gains) != 3:
        return False
    return set_gains(node, target_node, prefix, gains["kp"], gains["ki"], gains["kd"])


def configure_gimbal_safety(loop: str, node_name: str) -> dict[str, object]:
    """Bound gimbal reference/torque slews before probing closed-loop tools."""
    if not str(loop).startswith("gimbal_"):
        return {}
    target = node_name if node_name else "/gimbal_controller"
    snapshot: dict[str, object] = {}
    for name, value in (("max_torque_slew_nm_s", 1.0),
                        ("aim_max_slew_rad_s", 0.5),
                        ("aim_max_slew_pitch_rad_s", 0.5)):
        snapshot[name] = get_param(name, target=target)
        try:
            set_param(name, value, target=target, tries=4, quiet=True)
            print(f"[safety] {target} {name}={value}", flush=True)
        except Exception as exc:  # noqa: BLE001
            print(f"[warn] could not set {target} {name}: {exc}", flush=True)
    return snapshot


def restore_gimbal_safety(snapshot: dict[str, object], node_name: str):
    if not snapshot:
        return
    target = node_name if node_name else "/gimbal_controller"
    for name, value in snapshot.items():
        if not is_finite(value):
            continue
        try:
            set_param(name, value, target=target, tries=4, quiet=True)
            print(f"[safety] restored {target} {name}={value}", flush=True)
        except Exception as exc:  # noqa: BLE001
            print(f"[warn] could not restore {target} {name}: {exc}", flush=True)


# =============================================================================
#  CLI commands
# =============================================================================
def parse_list(text: str) -> list[float]:
    vals = [float(x) for x in text.split(",") if x.strip()]
    if not vals or not all(is_finite(v) for v in vals):
        raise ValueError(f"invalid numeric list: {text!r}")
    return vals


def validate_amp(loop: str, amp: float, amp_limit: Optional[float]) -> float:
    amp = require_finite("amp", amp)
    if amp_limit is None and str(loop).startswith("gimbal_"):
        amp_limit = 0.5
    if amp_limit is not None:
        amp_limit = require_finite("amp_limit", amp_limit, lo=0.0, allow_zero=False)
        if abs(amp) > amp_limit:
            raise ValueError(f"|amp|={abs(amp)} exceeds amp_limit={amp_limit}")
    return amp


def effective_slew_rate(loop: str, requested: Optional[float]) -> float:
    if requested is None:
        return 0.5 if str(loop).startswith("gimbal_") else 0.0
    return require_finite("slew_rate", requested, lo=0.0)


def cmd_step(node: TunerNode, args):
    probe = node.probe_value_for(args.loop, args.probe_value)
    if not node.wait_for_loop(args.loop, args.wait, probe_value=probe):
        print(f"error: no telemetry for {args.loop}")
        return 1
    slew = effective_slew_rate(args.loop, args.slew_rate)
    baseline = node.baseline_for(args.loop, probe)
    fn = limit_slew(make_step(args.amp, args.step_at, args.ramp_sec, baseline), slew)
    print(f"==> step loop={args.loop} amp={args.amp} ramp={args.ramp_sec}s slew={slew}")
    samples = node.run(args.loop, fn, args.duration)
    if args.out:
        save_csv(args.out, samples, {"loop": args.loop, "type": "step",
                                     "amp": args.amp, "ramp_sec": args.ramp_sec,
                                     "slew_rate": slew,
                                     "coordinate": "loop-specific; gimbal angle = control coordinate"})
        print(f"    saved {len(samples)} samples to {args.out}")
    print("    metrics:", compute_metrics(samples, args.step_at))
    return 0


def cmd_square(node: TunerNode, args):
    probe = node.probe_value_for(args.loop, args.probe_value)
    if not node.wait_for_loop(args.loop, args.wait, probe_value=probe):
        print(f"error: no telemetry for {args.loop}")
        return 1
    slew = effective_slew_rate(args.loop, args.slew_rate)
    baseline = node.baseline_for(args.loop, probe)
    fn = limit_slew(make_square(args.amp, args.freq, baseline), slew)
    print(f"==> square loop={args.loop} amp={args.amp} freq={args.freq}Hz slew={slew}")
    samples = node.run(args.loop, fn, args.duration)
    if args.out:
        save_csv(args.out, samples, {"loop": args.loop, "type": "square",
                                     "amp": args.amp, "freq": args.freq,
                                     "slew_rate": slew,
                                     "coordinate": "loop-specific; gimbal angle = control coordinate"})
        print(f"    saved {len(samples)} samples to {args.out}")
    print("    metrics:", compute_metrics(samples))
    return 0


def cmd_chirp(node: TunerNode, args):
    probe = node.probe_value_for(args.loop, args.probe_value)
    if not node.wait_for_loop(args.loop, args.wait, probe_value=probe):
        print(f"error: no telemetry for {args.loop}")
        return 1
    slew = effective_slew_rate(args.loop, args.slew_rate)
    baseline = node.baseline_for(args.loop, probe)
    fn = limit_slew(make_chirp(args.amp, args.f0, args.f1, args.duration, baseline), slew)
    print(f"==> chirp loop={args.loop} amp={args.amp} {args.f0}->{args.f1}Hz slew={slew}")
    samples = node.run(args.loop, fn, args.duration)
    if args.out:
        save_csv(args.out, samples, {"loop": args.loop, "type": "chirp",
                                     "amp": args.amp, "f0": args.f0, "f1": args.f1,
                                     "slew_rate": slew,
                                     "coordinate": "loop-specific; gimbal angle = control coordinate"})
        print(f"    saved {len(samples)} samples to {args.out}")
    print(f"    recorded {len(samples)} samples")
    return 0


def cmd_metrics(node, args):
    samples = load_csv(args.csv)
    print(f"{args.csv}: {len(samples)} samples")
    print(compute_metrics(samples, args.step_at))
    return 0


def cmd_autotune(node: TunerNode, args):
    probe = node.probe_value_for(args.loop, args.probe_value)
    if not node.wait_for_loop(args.loop, args.wait, probe_value=probe):
        print(f"error: no telemetry for {args.loop}")
        return 1
    baseline = node.baseline_for(args.loop, probe)
    kp_list = parse_list(args.kp)
    ki_list = parse_list(args.ki)
    kd_list = parse_list(args.kd)
    if not (kp_list and ki_list and kd_list):
        print("error: empty gain candidate list")
        return 1
    original = get_gains(args.node, args.prefix)
    if not original:
        print("[error] could not snapshot original gains; refusing to change them")
        return 1
    slew = effective_slew_rate(args.loop, args.slew_rate)
    make_signal = lambda: limit_slew(
        make_step(args.amp, 0.2, max(0.2, args.duration * 0.1), baseline), slew)
    combos = list(itertools.product(kp_list, ki_list, kd_list))
    total = len(combos)
    print(f"==> autotune loop={args.loop} node={args.node} prefix={args.prefix}")
    print(f"    {total} combinations, at most {args.iters} trials, {args.duration}s each")

    trials: list[Trial] = []
    best: Trial | None = None
    count = 0
    try:
        for kp, ki, kd in combos:
            if count >= args.iters:
                break
            count += 1
            print(f"\n[{count}/{min(args.iters, total)}] kp={kp} ki={ki} kd={kd}")
            if not set_gains(node, args.node, args.prefix, kp, ki, kd):
                continue
            node._spin(0.2)
            samples = node.run(args.loop, make_signal(), args.duration, settle=0.2)
            m = compute_metrics(samples, 0.2)
            cost = cost_of(m, target_overshoot=args.target_overshoot)
            trials.append(Trial(kp, ki, kd, cost, m))
            print(f"    cost={cost:.4f}  {m}")
            if best is None or cost < best.cost:
                best = Trial(kp, ki, kd, cost, m)
                print("    * current best")
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        node.stop_injection()
        if args.apply and best is not None:
            if not set_gains(node, args.node, args.prefix, best.kp, best.ki, best.kd):
                print("[warn] failed to apply best gains; restoring original")
                restore_gains(node, args.node, args.prefix, original)
        else:
            if original:
                restore_gains(node, args.node, args.prefix, original)

    if not trials:
        print("no valid trials")
        return 1
    print("\n================ result ================")
    for t in sorted(trials, key=lambda x: x.cost)[:5]:
        print(f"  kp={t.kp:<8} ki={t.ki:<8} kd={t.kd:<8} cost={t.cost:.4f}  {t.metrics}")
    if best is not None:
        print(f"\nbest: kp={best.kp} ki={best.ki} kd={best.kd}")
    return 0


# =============================================================================
#  Argument parsing / main
# =============================================================================
def add_common(p):
    p.add_argument("--loop", required=True)
    p.add_argument("--duration", type=float, default=2.0)
    p.add_argument("--out")
    p.add_argument("--wait", type=float, default=5.0)
    p.add_argument("--probe-value", type=float, default=0.0,
                   help="bounded value used only to make LoopTester start reporting")
    p.add_argument("--ramp-sec", type=float, default=0.2, help="step rise time [s]")
    p.add_argument("--slew-rate", type=float, default=None,
                   help="signal slope limit; default 0.5 for gimbal_* loops")
    p.add_argument("--amp-limit", type=float, default=None,
                   help="maximum |amp|; default 0.5 for gimbal_* loops")


def validate_common(args):
    require_finite("--duration", args.duration, lo=0.01, hi=600.0)
    require_finite("--wait", args.wait, lo=0.0, hi=120.0)
    require_finite("--probe-value", args.probe_value)
    require_finite("--ramp-sec", args.ramp_sec, lo=0.0, hi=10.0)
    if args.slew_rate is not None:
        require_finite("--slew-rate", args.slew_rate, lo=0.0, hi=1e6)
    if args.amp_limit is not None:
        require_finite("--amp-limit", args.amp_limit, lo=0.0, allow_zero=False)
    if hasattr(args, "amp"):
        validate_amp(args.loop, args.amp, args.amp_limit)


def main():
    ap = argparse.ArgumentParser(prog="sentry-tune", description="sentry PID identification")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("step")
    add_common(p)
    p.add_argument("--amp", type=float, required=True)
    p.add_argument("--step-at", type=float, default=0.3)
    p.set_defaults(func=cmd_step)

    p = sub.add_parser("square")
    add_common(p)
    p.add_argument("--amp", type=float, required=True)
    p.add_argument("--freq", type=float, default=0.5)
    p.set_defaults(func=cmd_square)

    p = sub.add_parser("chirp")
    add_common(p)
    p.add_argument("--amp", type=float, required=True)
    p.add_argument("--f0", type=float, default=0.5)
    p.add_argument("--f1", type=float, default=30.0)
    p.set_defaults(func=cmd_chirp)

    p = sub.add_parser("metrics")
    p.add_argument("csv")
    p.add_argument("--step-at", type=float, default=0.3)
    p.set_defaults(func=cmd_metrics)

    p = sub.add_parser("autotune")
    add_common(p)
    p.add_argument("--node", required=True)
    p.add_argument("--prefix", required=True)
    p.add_argument("--kp", required=True)
    p.add_argument("--ki", required=True)
    p.add_argument("--kd", required=True)
    p.add_argument("--iters", type=int, default=12)
    p.add_argument("--amp", type=float, required=True)
    p.add_argument("--target-overshoot", type=float, default=15.0)
    p.add_argument("--apply", action="store_true")
    p.set_defaults(func=cmd_autotune)

    args = ap.parse_args()

    if args.cmd == "metrics":
        return cmd_metrics(None, args)

    try:
        validate_common(args)
        if hasattr(args, "step_at"):
            require_finite("--step-at", args.step_at, lo=0.0)
        if hasattr(args, "freq"):
            require_finite("--freq", args.freq, lo=0.0, allow_zero=False)
        if hasattr(args, "f0") and hasattr(args, "f1"):
            require_finite("--f0", args.f0, lo=0.0)
            f1 = require_finite("--f1", args.f1, lo=0.0)
            if not (args.f0 < f1):
                raise ValueError("--f1 must be greater than --f0")
        if hasattr(args, "iters"):
            if args.iters <= 0:
                raise ValueError("--iters must be positive")
            for name in ("kp", "ki", "kd"):
                vals = parse_list(getattr(args, name))
                if any(v < 0.0 for v in vals):
                    raise ValueError(f"--{name} candidates must be non-negative")
            require_finite("--target-overshoot", args.target_overshoot, lo=0.0)
    except ValueError as exc:
        ap.error(str(exc))

    rclpy.init()
    node = TunerNode()
    safety: dict[str, object] = {}
    try:
        target = args.node if hasattr(args, "node") else "/gimbal_controller"
        safety = configure_gimbal_safety(args.loop, target)
        rc = args.func(node, args)
    except KeyboardInterrupt:
        node.stop_injection()
        rc = 130
    finally:
        try:
            node.stop_injection()
        except Exception:
            pass
        safe_target = args.node if hasattr(args, "node") else "/gimbal_controller"
        if str(getattr(args, "loop", "")).startswith("gimbal_"):
            restore_safe_params(target=safe_target)
        restore_gimbal_safety(safety, safe_target)
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.shutdown()
    return int(rc)


if __name__ == "__main__":
    raise SystemExit(main())
