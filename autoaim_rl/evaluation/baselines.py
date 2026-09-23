"""Classical baselines the RL must beat (project goal §19).

Baseline A is constant-velocity prediction; Baseline B is the causal ring estimator the audit asked
for ("a causal centre/rotation estimator is still required before claiming sim2real parity").  Both
only ever touch information a real chain has: measured plate positions (with their own history) and
the configured ring radius.  No simulator truth, no privileged channels.

They produce a *hit-point correction* Δ so they can be driven through exactly the same
observation -> ballistic -> PID -> gimbal path as the policy.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np


@dataclass
class ConstantVelocityPolicy:
    """Baseline A: lead the measured position with a finite-difference velocity."""

    history: list[tuple[float, np.ndarray, int]] = field(default_factory=list)

    def reset(self) -> None:
        self.history.clear()

    def __call__(self, position: np.ndarray, t: float, flight_s: float) -> np.ndarray:
        self.history.append((float(t), np.asarray(position, float)))
        self.history = self.history[-4:]
        if len(self.history) < 2:
            return np.zeros(3)
        times = np.array([h[0] for h in self.history])
        points = np.stack([h[1] for h in self.history])
        centred = times - times.mean()
        denom = float((centred ** 2).sum())
        if denom <= 1e-12:
            return np.zeros(3)
        velocity = (centred[:, None] * (points - points.mean(axis=0))).sum(axis=0) / denom
        return velocity * flight_s


@dataclass
class RingEkfPolicy:
    """Baseline B: estimate the ring centre and rotation rate, then lead around the ring.

    The estimator is deliberately simple and *causal*: associate consecutive measurements by
    nearest neighbour (a real tracker's job), intersect two circles of the known radius to place
    the centre, and difference the unwrapped plate phase for ω.  It is the same *information* the
    policy has, so a comparison is meaningful.
    """

    ring_radius_m: float = 0.3205
    max_association_m: float = 0.25
    history: list[tuple[float, np.ndarray]] = field(default_factory=list)
    centre: np.ndarray | None = None
    omega: float = 0.0
    _last_t: float = 0.0

    def reset(self) -> None:
        self.history.clear()
        self.centre = None
        self.omega = 0.0

    def _associate(self, position: np.ndarray) -> int | None:
        """Associate a new measurement, including across a plate switch.

        A spinning ring presents a *different* plate every ~90 degrees, so nearest neighbour alone
        resets the estimator every few frames (measured: omega came out -8.15 instead of +10 at
        10 rad/s, and the estimate collapsed towards Baseline A).  When the nearest-neighbour test
        fails we therefore predict where the *other three* plates should be from the current
        centre/omega and accept the measurement if it lands on one of them -- the rotation-model
        association the reference tracker uses.
        """

        if not self.history or self.centre is None or abs(self.omega) < 1e-3:
            if not self.history:
                return 0
            return (0 if float(np.linalg.norm(position - self.history[-1][1]))
                    <= self.max_association_m else None)
        t_last = self.history[-1][0]
        dt = max(self._last_t - t_last, 0.0)
        phase = math.atan2(position[1] - self.centre[1], position[0] - self.centre[0])
        phase_last = math.atan2(self.history[-1][1][1] - self.centre[1],
                                self.history[-1][1][0] - self.centre[0])
        predicted = phase_last + self.omega * dt
        for k in (0, 1, 2, 3, -1, -2, -3):
            delta = (phase - (predicted + k * math.pi / 2.0) + math.pi) % (2 * math.pi) - math.pi
            if abs(delta) * self.ring_radius_m <= self.max_association_m:
                # the *accumulated* plate index is what lets the phase be unwrapped across
                # switches: each accepted plate shifts the reference by k * 90 degrees
                return self.history[-1][2] + k
        return None

    def _fit_centre(self, points: np.ndarray) -> np.ndarray | None:
        """Least-squares centre for ``|p_i - c| = R`` (Gauss-Newton, prior behind the plates).

        Two-circle intersection has a mirror ambiguity that is *not* resolved by "further from the
        muzzle" -- for a near-side plate the reflection is the further one (measured: the centre
        estimate came out at 5.44 instead of 5.00 and the rotation sign flipped).  Fitting all
        samples with the known radius removes the ambiguity entirely.
        """

        if len(points) < 2:
            return None
        prior = points.mean(axis=0)[:2]
        norm = float(np.linalg.norm(prior))
        if norm < 1e-6:
            return None
        centre = prior + self.ring_radius_m * (prior / norm)
        for _ in range(8):
            rel = centre[None, :] - points[:, :2]
            dist = np.linalg.norm(rel, axis=1).clip(1e-6)
            residual = dist - self.ring_radius_m
            jac = rel / dist[:, None]
            jtj = jac.T @ jac + 1e-6 * np.eye(2)
            step = np.linalg.solve(jtj, jac.T @ residual)
            centre = centre - step
            if float(np.linalg.norm(step)) < 1e-9:
                break
        return np.array([centre[0], centre[1], float(points[0][2])])

    def __call__(self, position: np.ndarray, t: float, flight_s: float) -> np.ndarray:
        position = np.asarray(position, float)
        self._last_t = float(t)
        index = self._associate(position)
        if index is None:
            self.reset()
            self._last_t = float(t)
            index = 0
        self.history.append((float(t), position, int(index)))
        self.history = self.history[-6:]
        if len(self.history) >= 2:
            centre = self._fit_centre(np.stack([p for _, p, _ in self.history]))
            if centre is not None:
                self.centre = centre if self.centre is None else 0.5 * (self.centre + centre)
        if self.centre is not None and len(self.history) >= 2:
            times = np.array([h[0] for h in self.history])
            # un-shift each sample back to the first plate's reference, then fit the slope: the raw
            # phase jumps by 90 degrees at every switch and no unwrap can recover from that
            phases = np.array([math.atan2(p[1] - self.centre[1], p[0] - self.centre[0])
                               - idx * math.pi / 2.0 for _, p, idx in self.history])
            phases = np.unwrap(phases)
            centred = times - times.mean()
            denom = float((centred ** 2).sum())
            if denom > 1e-12:
                self.omega = float((centred * (phases - phases.mean())).sum() / denom)
        if self.centre is None:
            return np.zeros(3)
        phase = math.atan2(position[1] - self.centre[1], position[0] - self.centre[0])
        future = phase + self.omega * flight_s
        predicted = self.centre + self.ring_radius_m * np.array(
            [math.cos(future), math.sin(future), 0.0])
        predicted[2] = position[2]
        return predicted - position
