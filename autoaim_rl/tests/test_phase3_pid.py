"""Phase 3 acceptance: gimbal PID with the real firmware gains (goal §6/§7/§11)."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "isaac" / "autoaim"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from common.config import load_config           # noqa: E402
from control.pid import Gimbal, GimbalAxisPlant, Pid, PidGains  # noqa: E402

DT = 1.0 / 1000.0            # the PID runs at 1 kHz on the STM32 (configs/deployment.yaml)


def _gimbal() -> Gimbal:
    g = Gimbal.from_config(load_config("robot"))
    g.reset()
    return g


def _run(g: Gimbal, yaw_ref, pitch_ref, seconds: float = 1.5) -> dict:
    peak = {"yaw": 0.0, "pitch": 0.0}
    err_y = err_p = 0.0
    for _ in range(int(seconds / DT)):
        out = g.step(yaw_ref, pitch_ref, DT) if not callable(yaw_ref) else g.step(
            yaw_ref(len(peak)), pitch_ref(len(peak)), DT)
        peak["yaw"] = max(peak["yaw"], abs(out["yaw_rate"]))
        peak["pitch"] = max(peak["pitch"], abs(out["pitch_rate"]))
    return {"peak": peak, "yaw": g.yaw["plant"].angle, "pitch": g.pitch["plant"].angle}


class PidUnitTests(unittest.TestCase):
    def test_gains_are_validated(self):
        base = dict(kp=1.0, ki=0.0, kd=0.0, max_out=1.0, max_iout=0.1)
        for bad in ({"kp": -1.0}, {"max_out": 0.0}, {"kd": float("nan")}):
            kwargs = dict(base)
            kwargs.update(bad)
            with self.assertRaises(ValueError, msg=str(bad)):
                PidGains(**kwargs)

    def test_output_and_integral_are_clamped(self):
        pid = Pid(PidGains(kp=10.0, ki=5.0, kd=0.0, max_out=1.0, max_iout=0.05))
        for _ in range(200):
            out = pid.step(1.0, 0.0, DT)
            self.assertLessEqual(abs(out), 1.0)
            self.assertLessEqual(abs(pid.integral), 0.05 + 1e-12)

    def test_derivative_filter_does_not_change_the_sign(self):
        pid = Pid(PidGains(kp=1.0, ki=0.0, kd=10.0, max_out=100.0, max_iout=1.0))
        first = pid.step(1.0, 0.0, DT)
        second = pid.step(1.0, 0.5, DT)
        self.assertGreater(first, 0.0)
        self.assertLess(second, first)          # the error shrank, so the derivative term is negative

    def test_plant_rejects_bad_input(self):
        plant = GimbalAxisPlant(0.2, 0.01, 0.01)
        with self.assertRaises(ValueError):
            plant.step(float("nan"), DT)
        with self.assertRaises(ValueError):
            plant.step(0.1, 0.0)
        with self.assertRaises(ValueError):
            GimbalAxisPlant(0.0, 0.01, 0.01)


class GimbalTrackingTests(unittest.TestCase):
    def test_config_carries_the_real_firmware_gains(self):
        g = _gimbal()
        self.assertAlmostEqual(g.yaw["pos"].g.kp, 18.0, places=9)
        self.assertAlmostEqual(g.yaw["pos"].g.kd, 0.18, places=9)
        self.assertAlmostEqual(g.yaw["vel"].g.kp, 1.482, places=9)
        self.assertAlmostEqual(g.pitch["pos"].g.kp, 20.0, places=9)
        self.assertAlmostEqual(g.pitch["vel"].g.max_out, 0.9, places=9)   # torque limit
        self.assertAlmostEqual(g.yaw["vel"].g.max_out, 1.0, places=9)

    def test_yaw_step_settles_like_the_real_bench(self):
        g = _gimbal()
        res = _run(g, 0.2, 0.0, seconds=1.5)
        # sentry.yaml records 到位误差 0.0024 rad for this step; we require the same order
        self.assertLess(abs(res["yaw"] - 0.2), 0.005, res["yaw"])

    def test_no_sustained_oscillation(self):
        g = _gimbal()
        _run(g, 0.2, 0.0, seconds=1.0)
        angles = []
        for _ in range(int(0.5 / DT)):
            out = g.step(0.2, 0.0, DT)
            angles.append(out["yaw"])
        # last half second: the axis must sit still, not hunt around the setpoint
        self.assertLess(max(angles) - min(angles), 0.01)

    def test_sine_tracking_lags_but_follows(self):
        g = _gimbal()
        amp, freq = 0.2, 0.5              # peak rate 0.63 rad/s: inside the axis' capability

        def ref(i: int) -> float:
            return amp * math.sin(2.0 * math.pi * freq * i * DT)

        def rate(i: int) -> float:
            return amp * 2.0 * math.pi * freq * math.cos(2.0 * math.pi * freq * i * DT)

        errors, errors_no_ff = [], []
        for i in range(int(4.0 / DT)):
            out = g.step(ref(i), 0.0, DT, yaw_rate_ff=rate(i))
            if i * DT > 2.0:                     # after the transient
                errors.append(abs(out["yaw"] - ref(i)))
        self.assertLess(max(errors), 0.03)
        # Without the reference-rate feed-forward the same loop cannot follow the reference at
        # all -- this is the team's own finding ("kp 单改不够，前馈才是正解") reproduced in sim.
        plain = _gimbal()
        for i in range(int(4.0 / DT)):
            out = plain.step(ref(i), 0.0, DT)
            if i * DT > 2.0:
                errors_no_ff.append(abs(out["yaw"] - ref(i)))
        self.assertGreater(max(errors_no_ff), 2.0 * max(errors))

    def test_axis_saturates_beyond_its_acceleration_capability(self):
        """Documented limit, not a bug: 1 N·m on 0.2 kg·m² is 5 rad/s².

        A 0.5 rad / 0.5 Hz reference needs ~1.6 rad/s and ~10 rad/s², so the axis saturates and
        the error blows up regardless of the feed-forward.  The real gimbal follows ~2 rad/s
        targets with ~0.045 rad of error, so either its torque is higher or its output inertia is
        lower than this calibration -- flagged as an open real-to-sim item in PHASE1_2_REPORT.md.
        """

        g = _gimbal()

        def ref(i: int) -> float:
            return 0.5 * math.sin(2.0 * math.pi * 0.5 * i * DT)

        def rate(i: int) -> float:
            return 0.5 * 2.0 * math.pi * 0.5 * math.cos(2.0 * math.pi * 0.5 * i * DT)

        worst = 0.0
        for i in range(int(4.0 / DT)):
            out = g.step(ref(i), 0.0, DT, yaw_rate_ff=rate(i))
            if i * DT > 2.0:
                worst = max(worst, abs(out["yaw"] - ref(i)))
        self.assertGreater(worst, 0.3)
        self.assertLessEqual(g.yaw["vel"].g.max_out, g.yaw["plant"].torque_limit + 1e-9)

    def test_pitch_gravity_feedforward_reduces_the_steady_error(self):
        without = Gimbal.from_config(load_config("robot"))
        without.pitch_ff = 0.0
        without.reset()
        for _ in range(int(1.5 / DT)):
            without.step(0.0, 0.0, DT)
        err_no_ff = abs(without.pitch["plant"].angle)
        with_ff = _gimbal()
        for _ in range(int(1.5 / DT)):
            with_ff.step(0.0, 0.0, DT)
        err_ff = abs(with_ff.pitch["plant"].angle)
        self.assertLess(err_ff, err_no_ff)
        self.assertLess(err_ff, 0.01)

    def test_pitch_travel_limit_is_respected(self):
        g = _gimbal()
        for _ in range(int(3.0 / DT)):
            g.step(0.0, 1.5, DT)                 # ask for far beyond the limit
        lo, hi = g.pitch["plant"].angle_limit
        self.assertLessEqual(g.pitch["plant"].angle, hi + 1e-9)
        self.assertGreaterEqual(g.pitch["plant"].angle, lo - 1e-9)

    def test_torque_command_never_exceeds_the_limit(self):
        g = _gimbal()
        limit_y = g.yaw["plant"].torque_limit
        for _ in range(int(0.5 / DT)):
            out = g.step(1.0, 0.5, DT)           # far outside the travel, max error
            self.assertLessEqual(abs(out["yaw_torque"]), limit_y + 1e-9)


if __name__ == "__main__":
    unittest.main()
