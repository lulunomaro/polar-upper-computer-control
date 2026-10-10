"""The control loop the robot runs: tracker frames in, gimbal references out.

The Isaac line's NUC node (`nuc_bringup/rl_autoaim_node.py`) carries its loop inline, which is why none
of its timing or safety behaviour could be checked off the robot.  This is the twin line's equivalent,
split so the part that can be wrong in an interesting way -- when to move, when to hold, when the
trigger is allowed -- is a plain object with no ROS in it, and the rclpy node is a thin adapter that
forwards topics into :meth:`AutoAimLoop.on_frame` / :meth:`AutoAimLoop.on_gimbal` and publishes what
:meth:`AutoAimLoop.tick` returns.

Conventions kept from the existing node, because the robot does not care which policy line is inside:

* the loop only moves while the feed is fresh (``frame_timeout_s``, the NUC node used 0.20 s); a stale
  feed holds the last reference instead of chasing a frozen measurement -- that failure mode is exactly
  what made the NUC trial sweep the gimbal across the map;
* the reference is velocity-, acceleration- **and joint-range** limited, by the bridge's
  ``SafetyWrapper.filter_reference`` (``configs/deployment.yaml``'s ``safety.*`` via ``load_limits``), so a
  bad frame cannot produce a step command or an out-of-travel reference.  This loop used to carry its own
  copy of the ramp with the numbers as constructor defaults; since 2026-09-26 it delegates, so the yaml is
  the single source of truth;
* gimbal callbacks must remain fresh (``gimbal_timeout_s``, default 0.20 s); future or
  non-finite frame/state timestamps are rejected before inference;
* anything non-finite, or a halt (the NUC node's ``/tmp/rl_aa/stop`` file), holds the reference and
  forbids firing.

The trigger itself is *not* re-implemented here: ``PnpActorBridge`` already runs the safety wrapper
(measurement age, cooldown, aim-error gate), and a second copy of those rules is how the two drift.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math

from deployment.njust_frame import NjustFrame, selected_sample


@dataclass
class LoopCommand:
    """One control tick's output: the reference angles plus the trigger and a reason string."""

    yaw_ref: float
    pitch_ref: float
    fire: bool
    tracking: bool
    reason: str = "ok"
    telemetry: dict = field(default_factory=dict)


class AutoAimLoop:
    """Transport-free control loop around a ``PnpActorBridge``."""

    def __init__(self, bridge, *, frame_timeout_s: float = 0.2,
                 gimbal_timeout_s: float = 0.2,
                 max_yaw_velocity: float = 3.0, max_pitch_velocity: float = 2.5,
                 max_yaw_accel: float = 200.0, max_pitch_accel: float = 150.0) -> None:
        for name, value in (("frame_timeout_s", frame_timeout_s),
                            ("gimbal_timeout_s", gimbal_timeout_s)):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        for name, value in (("max_yaw_velocity", max_yaw_velocity),
                            ("max_pitch_velocity", max_pitch_velocity),
                            ("max_yaw_accel", max_yaw_accel),
                            ("max_pitch_accel", max_pitch_accel)):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        self.bridge = bridge
        self.frame_timeout_s = float(frame_timeout_s)
        self.gimbal_timeout_s = float(gimbal_timeout_s)
        self.max_velocity = (float(max_yaw_velocity), float(max_pitch_velocity))
        self.max_accel = (float(max_yaw_accel), float(max_pitch_accel))
        self.reset()

    def reset(self) -> None:
        self._pending = None                  # a frame waiting for the next tick
        self._frame_t: float | None = None    # capture time of the newest frame
        self._gimbal_t: float | None = None
        self._yaw = self._pitch = 0.0
        self._yaw_rate = self._pitch_rate = 0.0
        self._ref = [0.0, 0.0]                 # published reference, [yaw, pitch]
        self._ref_rate = [0.0, 0.0]
        self._last_tick: float | None = None
        self._halted = False
        self.ticks = 0
        self.frames = 0
        self.holds = 0

    # -- inputs --------------------------------------------------------------------------
    def on_frame(self, frame: NjustFrame) -> bool:
        """Accept one tracker frame; returns whether it produced a usable sample."""

        sample = selected_sample(frame)
        self._frame_t = float(frame.capture_t)
        self.frames += 1
        if sample is None:
            self._pending = None
            return False
        self._pending = sample
        return True

    def on_gimbal(self, t: float, yaw: float, pitch: float, yaw_rate: float = 0.0,
                  pitch_rate: float = 0.0) -> None:
        self._gimbal_t = float(t)
        self._yaw, self._pitch = float(yaw), float(pitch)
        self._yaw_rate, self._pitch_rate = float(yaw_rate), float(pitch_rate)

    def halt(self) -> None:
        """Stop moving and forbid firing (the node calls this when its stop file appears)."""

        self._halted = True
        self._pending = None

    def resume(self) -> None:
        self._halted = False

    # -- output --------------------------------------------------------------------------
    def tick(self, now: float) -> LoopCommand:
        now = float(now)
        if not math.isfinite(now):
            self._pending = None
            return self._hold("invalid_clock")
        if self._last_tick is not None and now < self._last_tick:
            self._pending = None
            return self._hold("clock_regression")
        dt = 0.0 if self._last_tick is None else max(now - self._last_tick, 0.0)
        self._last_tick = now
        if dt > 0.05:                      # a gap in the control loop: do not integrate over it
            dt = 0.05
        self.ticks += 1
        if self._halted:
            return self._hold("halted")
        if self._gimbal_t is None:
            return self._hold("no_gimbal_state")
        if (not math.isfinite(self._gimbal_t)
                or not 0.0 <= now - self._gimbal_t <= self.gimbal_timeout_s):
            self._gimbal_t = None
            self._pending = None
            return self._hold("stale_or_invalid_gimbal_state")
        if not all(math.isfinite(v) for v in (self._yaw, self._pitch, self._yaw_rate,
                                              self._pitch_rate)):
            return self._hold("nonfinite_gimbal_state")
        if (self._frame_t is None or not math.isfinite(self._frame_t)
                or not 0.0 <= now - self._frame_t <= self.frame_timeout_s
                or self._pending is None):
            self._pending = None
            return self._hold("stale_feed")
        sample, self._pending = self._pending, None          # one frame feeds one tick, then held
        command = self.bridge.step(now, sample, self._yaw, self._pitch,
                                   self._yaw_rate, self._pitch_rate)
        if not (math.isfinite(command.yaw_ref) and math.isfinite(command.pitch_ref)):
            return self._hold("nonfinite_reference")
        yaw_ref, pitch_ref = self._limit_pair(command.yaw_ref, command.pitch_ref, dt)
        self._ref = [yaw_ref, pitch_ref]
        return LoopCommand(yaw_ref=yaw_ref, pitch_ref=pitch_ref, fire=bool(command.fire),
                           tracking=bool(command.tracking), reason="ok",
                           telemetry={"delta": command.delta, "flight_time": command.flight_time,
                                      "bridge_reason": command.reason,
                                      "shadow_sample": sample, "shadow_command": command})

    def _limit_pair(self, yaw_target: float, pitch_target: float, dt: float):
        """Ramp both axes under the *wrapper's* limits -- one implementation for the whole chain.

        ``SafetyWrapper.filter_reference`` already implements goal §24's velocity, acceleration **and
        absolute joint-range** limits from ``configs/deployment.yaml`` (``load_limits``), and until
        2026-09-26 nothing in the hot path called it: this loop carried its own copy with the numbers as
        constructor defaults (so editing the yaml changed nothing) and never applied the joint range at
        all -- a bad frame could command a pitch outside the mechanical stop and only the firmware would
        catch it.  A bridge without a wrapper (bare unit tests) still falls back to the local ramp.
        """

        safety = getattr(self.bridge, "safety", None)
        if safety is not None and dt > 0.0:
            yaw, pitch = safety.filter_reference(yaw_target, pitch_target, dt)
            self._ref_rate = [float(safety.state.yaw_rate), float(safety.state.pitch_rate)]
            return yaw, pitch
        return self._limit(0, yaw_target, dt), self._limit(1, pitch_target, dt)

    def _limit(self, axis: int, target: float, dt: float) -> float:
        """Move one reference axis towards ``target`` under the velocity and acceleration caps.

        A tracking loop that jumps is worse than one that lags: the PID downstream sees the step and the
        gimbal rings.  ``dt == 0`` (a repeated timestamp or the first tick) cannot move at all, which is
        also what the deployment config's velocity limit means at zero time.
        """

        current = self._ref[axis]
        max_velocity, max_accel = self.max_velocity[axis], self.max_accel[axis]
        if dt <= 0.0:
            return current
        previous_rate = self._ref_rate[axis]
        desired_rate = (target - current) / dt
        desired_rate = max(-max_velocity, min(max_velocity, desired_rate))
        max_delta_rate = max_accel * dt
        rate = max(previous_rate - max_delta_rate, min(previous_rate + max_delta_rate, desired_rate))
        rate = max(-max_velocity, min(max_velocity, rate))
        self._ref_rate[axis] = rate
        return current + rate * dt

    def _hold(self, reason: str) -> LoopCommand:
        # An inhibited sample must not become eligible after a later state/clock update.
        self._pending = None
        self.holds += 1
        self._ref_rate = [0.0, 0.0]
        safety = getattr(self.bridge, "safety", None)
        if safety is not None:
            # the ramp lives in the wrapper now: stopping means zeroing its rates too, or the next tick
            # would resume from the speed it had when the feed went stale
            safety.state.yaw_rate = 0.0
            safety.state.pitch_rate = 0.0
        return LoopCommand(yaw_ref=self._ref[0], pitch_ref=self._ref[1], fire=False,
                           tracking=False, reason=reason)
