"""Robust estimators shared by the twin, the MuJoCo harness and the deployment bridge.

The first member exists because of a measured prize: with a *truth* rotation rate, gating the learned
correction off while the target is stationary is worth +0.74 hits per episode on the best candidate and
+2.11 on the incumbent (`evaluation/reports/STATIC_GATE_20260924.md`), but the naive smoothed
dphase/dt that the harness and the bridge used gave a wash -- a single mis-associated armour plate can
drop the rate below the threshold mid-spin and silently switch the aim back to the analytic base.

``RotationRateEstimator`` keeps a short window of (time, phase) samples, unwraps the phase relative to
the newest sample, fits the slope and re-fits after dropping outliers (residual > k * MAD), which is the
standard defence against one bad sample.  It is deliberately small and dependency-free so both engines
and the deployment can use the identical implementation (goal §3: one implementation).
"""

from __future__ import annotations

from collections import deque
import math


def _slope(times: list[float], phases: list[float]) -> float:
    """Least-squares slope of ``phases`` against ``times``."""

    n = len(times)
    if n == 0:
        return 0.0
    mean_t = sum(times) / n
    mean_p = sum(phases) / n
    denom = sum((t - mean_t) ** 2 for t in times)
    if denom <= 1e-12:
        return 0.0
    return sum((t - mean_t) * (p - mean_p) for t, p in zip(times, phases)) / denom


def robust_slope(times: list[float], phases: list[float], *, min_samples: int = 4,
                 outlier_mad: float = 3.0, max_rate_rad_s: float = 40.0) -> float:
    """``_slope`` re-fitted once after dropping samples whose residual exceeds ``k * MAD``.

    Shared by both estimators so a change to the robust fit lands in one place.  The caller owns the
    unwrapping: ``phases`` must already be a continuous series, because unwrapping each sample
    independently towards the newest one folds a fast rotation into a sawtooth (measured: at 20 rad/s
    and 30 Hz the window spans 6.7 rad, and the folded fit reports 0.24 rad/s).
    """

    slope = _slope(times, phases)
    residuals = [p - slope * t for t, p in zip(times, phases)]
    ordered = sorted(residuals)
    median = ordered[len(ordered) // 2]
    deviations = sorted(abs(r - median) for r in residuals)
    mad = deviations[len(deviations) // 2]
    if mad > 1e-9:
        keep = [(t, p) for t, p, r in zip(times, phases, residuals)
                if abs(r - median) <= outlier_mad * mad]
        if len(keep) >= min_samples:
            slope = _slope([k[0] for k in keep], [k[1] for k in keep])
    return max(-max_rate_rad_s, min(max_rate_rad_s, slope))


class RotationRateEstimator:
    """Robust dphase/dt from a stream of (t, phase) samples, in rad/s."""

    def __init__(self, window: int = 10, min_samples: int = 4, outlier_mad: float = 3.0,
                 max_rate_rad_s: float = 40.0) -> None:
        if window < min_samples:
            raise ValueError("window must be >= min_samples")
        self.window = int(window)
        self.min_samples = int(min_samples)
        self.outlier_mad = float(outlier_mad)
        self.max_rate = float(max_rate_rad_s)
        self._samples: deque[tuple[float, float]] = deque(maxlen=self.window)
        self._rate = 0.0

    def reset(self) -> None:
        self._samples.clear()
        self._rate = 0.0

    @property
    def rate(self) -> float:
        """The newest estimate; 0.0 until ``min_samples`` samples have arrived."""

        return self._rate

    @property
    def ready(self) -> bool:
        return len(self._samples) >= self.min_samples

    def update(self, t: float, phase: float) -> float:
        """Add one sample and return the new estimate."""

        if not (math.isfinite(t) and math.isfinite(phase)):
            return self._rate
        self._samples.append((float(t), float(phase)))
        if len(self._samples) < self.min_samples:
            return self._rate
        t_end, phase_end = self._samples[-1]
        times = [s[0] - t_end for s in self._samples]
        phases = [self._unwrap_near(s[1], phase_end) for s in self._samples]
        self._rate = self._fit_rate(times, phases)
        return self._rate

    @staticmethod
    def _unwrap_near(phase: float, reference: float) -> float:
        """Map ``phase`` to the branch closest to ``reference`` (within +-pi of the window)."""

        return reference + (phase - reference + math.pi) % (2.0 * math.pi) - math.pi

    def _fit_rate(self, times: list[float], phases: list[float]) -> float:
        return robust_slope(times, phases, min_samples=self.min_samples,
                            outlier_mad=self.outlier_mad, max_rate_rad_s=self.max_rate)

    @staticmethod
    def _slope(times: list[float], phases: list[float]) -> float:
        return _slope(times, phases)


class LockOnRateEstimator:
    """Spin rate from a *raw armour-yaw* stream, without ever knowing which plate is which (B1).

    The PnP stream reports the yaw of whichever armour plate it saw, and four identical plates sit
    every ``spacing`` radians, so consecutive reports jump by a multiple of the spacing.  Hand the raw
    stream to ``RotationRateEstimator`` and it reports 0 rad/s at every spin rate: measured error
    equals the true rate (column A of ``evaluation/reports/B1_FEASIBILITY_20260924.md``).

    Each detection instead has a small set of candidate phases (the report plus ``k * spacing``).  Pick
    the candidate closest to the phase predicted from the running rate, then fit the rate over the
    *associated* phases.  That is what a tracker on the robot can do with the data it already has --
    no plate identity, no privileged input.

    The association has to own its own unwrapping.  ``RotationRateEstimator`` maps every sample into
    (+-pi) of the newest one, which is fine for a phase stream whose total motion inside the window
    stays under a turn -- but this estimator's whole job is the fast case: at 20 rad/s and 30 Hz the
    window spans 6.7 rad, the fold turns it into a sawtooth, and the fit collapses to 0.24 rad/s
    (measured 2026-09-25, column D of the probe before this fix).  So the associated phase is kept
    continuous and ``robust_slope`` -- the same MAD-rejecting fit the other estimator uses -- runs on
    the continuous series.
    """

    def __init__(self, spacing: float = math.pi / 2.0, window: int = 10, min_samples: int = 4,
                 outlier_mad: float = 3.0, max_rate_rad_s: float = 40.0) -> None:
        if spacing <= 0.0:
            raise ValueError("spacing must be positive")
        if window < min_samples:
            raise ValueError("window must be >= min_samples")
        self.spacing = float(spacing)
        self.window = int(window)
        self.min_samples = int(min_samples)
        self.outlier_mad = float(outlier_mad)
        self.max_rate = float(max_rate_rad_s)
        self._samples: deque[tuple[float, float]] = deque(maxlen=self.window)
        self._phase: float | None = None
        self._time: float | None = None
        self._rate = 0.0

    def reset(self) -> None:
        self._samples.clear()
        self._phase = None
        self._time = None
        self._rate = 0.0

    @property
    def ready(self) -> bool:
        return len(self._samples) >= self.min_samples

    @property
    def rate(self) -> float:
        """The newest estimate; 0.0 until ``min_samples`` detections have been associated.

        A finite value from the first sample is deliberate: the observation channel carries this
        number, and every observation field has to be finite (same rule as ``measurement_age``).
        """

        return self._rate

    def update(self, t: float, armor_yaw: float) -> float:
        """Add one detection and return the new estimate (rad/s)."""

        t = float(t)
        yaw = float(armor_yaw)
        if not (math.isfinite(t) and math.isfinite(yaw)):
            return self._rate
        if self._phase is None or self._time is None:
            self._phase, self._time = yaw, t
            self._samples.append((t, yaw))
            return self._rate
        dt = t - self._time
        if dt <= 0.0:                      # duplicate, stale or out-of-order frame: keep the state
            return self._rate
        phase = self._associate(yaw, self._phase + self._rate * dt)
        self._phase, self._time = phase, t
        self._samples.append((t, phase))
        if len(self._samples) >= self.min_samples:
            times = [sample[0] - t for sample in self._samples]
            phases = [sample[1] - phase for sample in self._samples]
            self._rate = robust_slope(times, phases, min_samples=self.min_samples,
                                      outlier_mad=self.outlier_mad, max_rate_rad_s=self.max_rate)
        return self._rate

    def _associate(self, yaw: float, predicted: float) -> float:
        """The candidate phase closest to ``predicted``, each of them folded to within one turn."""

        best = predicted
        best_err = float("inf")
        for k in range(-4, 5):
            candidate = yaw + k * self.spacing
            candidate = predicted + (candidate - predicted + math.pi) % (2.0 * math.pi) - math.pi
            err = abs(candidate - predicted)
            if err < best_err:
                best, best_err = candidate, err
        return best


class IdPhaseEstimator:
    """Ring phase straight from ``(armor_yaw, plate_index)`` -- no candidate enumeration at all.

    The plate identity already says which of the four phases a detection belongs to, so the channel
    reduces to ``phase = armor_yaw - index * spacing`` unwrapped against the previous sample and fitted
    with the shared robust slope.  That is what the identity buys: the association step disappears, and
    with it the branch ambiguity that stops the association-only channel above ``spacing / (4 dt)``.

    This is the estimated channel B1 would add to the observation, so it lives here rather than in a
    probe: the design requires the twin, the harness and the deployment to run the *same* estimator, and a
    component that only exists inside a measurement script cannot satisfy that.  Measured on the twin with
    its own spin reversals on (``B1_ASSOCIATION_LIMITS_20260925.md`` section 5): p50 |error| 0.155-0.159
    rad/s and p90 <= 2.14, against a p90 of 51.9 at 20 rad/s for the association-only channel.

    Feeding an id-derived phase to :class:`LockOnRateEstimator` instead proves nothing -- that estimator
    enumerates ``yaw + k * spacing`` candidates anyway, so the identity cancels out (measured).
    """

    def __init__(self, spacing: float = math.pi / 2.0, window: int = 10, min_samples: int = 4,
                 outlier_mad: float = 3.0, max_rate_rad_s: float = 40.0) -> None:
        if spacing <= 0.0:
            raise ValueError("spacing must be positive")
        if window < min_samples:
            raise ValueError("window must be >= min_samples")
        self.spacing = float(spacing)
        self.window = int(window)
        self.min_samples = int(min_samples)
        self.outlier_mad = float(outlier_mad)
        self.max_rate = float(max_rate_rad_s)
        self._samples: deque[tuple[float, float]] = deque(maxlen=self.window)
        self._phase: float | None = None
        self._rate = 0.0

    def reset(self) -> None:
        self._samples.clear()
        self._phase = None
        self._rate = 0.0

    @property
    def ready(self) -> bool:
        return len(self._samples) >= self.min_samples

    @property
    def rate(self) -> float:
        """The newest estimate; 0.0 until ``min_samples`` detections have been associated."""

        return self._rate

    def update(self, t: float, armor_yaw: float, index: int) -> float:
        """Add one detection -- the reported yaw plus which plate it came from -- and return the rate."""

        raw = float(armor_yaw) - float(index) * self.spacing
        raw = (raw + math.pi) % (2.0 * math.pi) - math.pi
        if self._phase is None:
            self._phase = raw
        else:
            current = (self._phase + math.pi) % (2.0 * math.pi) - math.pi
            step = (raw - current + math.pi) % (2.0 * math.pi) - math.pi
            self._phase += step
        self._samples.append((float(t), self._phase))
        if len(self._samples) >= self.min_samples:
            times = [s[0] - float(t) for s in self._samples]
            phases = [s[1] - self._phase for s in self._samples]
            self._rate = robust_slope(times, phases, min_samples=self.min_samples,
                                      outlier_mad=self.outlier_mad, max_rate_rad_s=self.max_rate)
        return self._rate

class BatchedIdPhaseEstimator:
    """The tensor twin of :class:`IdPhaseEstimator`: one id-carrying rate per environment, vectorised.

    The twin runs thousands of environments, so the scalar estimator's Python loop is not usable there, and
    the regime gate has to read the *same* channel the deployment bridge does (goal §3: one implementation,
    two spellings).  Same window, same id-derived phase, same robust re-fit after dropping MAD outliers --
    :func:`tests.test_estimators` compares the two on one stream and requires them to agree.

    The phases are float32 tensors, so the agreement with the scalar version is ~1e-6 rather than exact.
    """

    def __init__(self, num_envs: int, device, spacing: float = math.pi / 2.0, window: int = 10,
                 min_samples: int = 4, outlier_mad: float = 3.0, max_rate_rad_s: float = 40.0) -> None:
        import torch

        if window < min_samples:
            raise ValueError("window must be >= min_samples")
        if spacing <= 0.0:
            raise ValueError("spacing must be positive")
        self._torch = torch
        self.spacing = float(spacing)
        self.window = int(window)
        self.min_samples = int(min_samples)
        self.outlier_mad = float(outlier_mad)
        self.max_rate = float(max_rate_rad_s)
        self.num_envs = int(num_envs)
        self.device = device
        self._t = torch.zeros((num_envs, self.window), device=device)
        self._p = torch.zeros((num_envs, self.window), device=device)
        self._count = torch.zeros(num_envs, dtype=torch.long, device=device)
        self._next = torch.zeros(num_envs, dtype=torch.long, device=device)
        self._phase = torch.zeros(num_envs, device=device)
        self._started = torch.zeros(num_envs, dtype=torch.bool, device=device)
        self.rate = torch.zeros(num_envs, device=device)

    @property
    def ready(self):
        """Per environment: the window holds at least ``min_samples`` frames, so `rate` is a fit."""

        return self._count >= self.min_samples

    def reset(self, mask=None) -> None:
        torch = self._torch
        if mask is None:
            self._count.zero_()
            self._next.zero_()
            self._phase.zero_()
            self._started.zero_()
            self.rate.zero_()
            return
        self._count[mask] = 0
        self._next[mask] = 0
        self._started[mask] = False
        self.rate[mask] = 0.0

    def update(self, t, armor_yaw, index, mask=None):
        """One detection per environment that has one: ``(t, armor_yaw, index)``, shape ``(n,)``.

        ``mask`` selects which environments actually received a detection this frame (the twin's camera
        fires on ~1/3 of its control ticks and per environment); the others keep the phase, the window and
        the rate they had.
        """

        torch = self._torch
        rows = torch.arange(self.num_envs, device=self.device)
        m = torch.ones_like(self._started) if mask is None else mask
        raw = torch.remainder(armor_yaw - index.to(armor_yaw.dtype) * self.spacing + math.pi,
                              2.0 * math.pi) - math.pi
        current = torch.remainder(self._phase + math.pi, 2.0 * math.pi) - math.pi
        step = torch.remainder(raw - current + math.pi, 2.0 * math.pi) - math.pi
        fresh_phase = self._phase + step
        # the first detection of an environment seeds the phase outright (as the scalar one does)
        self._phase = torch.where(m & self._started, fresh_phase, torch.where(m, raw, self._phase))
        self._started = self._started | m

        slot = self._next[:, None]
        written_t = self._t.gather(1, slot).squeeze(1)
        written_p = self._p.gather(1, slot).squeeze(1)
        self._t = self._t.scatter(1, slot, torch.where(m, t, written_t)[:, None])
        self._p = self._p.scatter(1, slot, torch.where(m, self._phase, written_p)[:, None])
        self._next = torch.where(m, (self._next + 1) % self.window, self._next)
        self._count = torch.where(m, (self._count + 1).clamp_max(self.window), self._count)

        ready = self._count >= self.min_samples
        if not bool(ready.any()):
            return self.rate
        # the window's unwritten slots hold zeros; they must not enter the fit (a four-sample window read
        # 6.73 rad/s against the scalar's 5.00 until this mask existed)
        slots = torch.arange(self.window, device=self.device)[None, :]
        valid = (slots < self._count[:, None]) & m[:, None]
        times = self._t - t[:, None]
        phases = self._p - self._phase[:, None]
        weights = valid.to(times.dtype)
        slope = self._slope(times, phases, weights=weights)
        residuals = phases - slope[:, None] * times
        residuals = torch.where(valid, residuals, torch.zeros_like(residuals))
        median = residuals.median(dim=1).values
        mad = (residuals - median[:, None]).abs().median(dim=1).values
        keep = torch.where(mad[:, None] > 1e-9,
                           (residuals - median[:, None]).abs() <= self.outlier_mad * mad[:, None],
                           torch.ones_like(residuals, dtype=torch.bool))
        weights = (keep & valid).to(times.dtype)
        enough = weights.sum(dim=1) >= self.min_samples
        refit = self._slope(times, phases, weights=weights)
        new_rate = torch.where(enough, refit, slope).clamp(-self.max_rate, self.max_rate)
        self.rate = torch.where(m & ready, new_rate, self.rate)
        return self.rate

    def _slope(self, times, phases, weights=None):
        torch = self._torch
        w = torch.ones_like(times) if weights is None else weights
        n = w.sum(dim=1).clamp_min(1e-6)
        mean_t = (w * times).sum(dim=1) / n
        mean_p = (w * phases).sum(dim=1) / n
        dt = times - mean_t[:, None]
        dp = phases - mean_p[:, None]
        denom = (w * dt * dt).sum(dim=1)
        numer = (w * dt * dp).sum(dim=1)
        return torch.where(denom > 1e-12, numer / denom.clamp_min(1e-12),
                           torch.zeros_like(denom))
