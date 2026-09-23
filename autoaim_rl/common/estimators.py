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
        slope = self._slope(times, phases)
        residuals = [p - slope * t for t, p in zip(times, phases)]
        median = sorted(residuals)[len(residuals) // 2]
        mad = sorted(abs(r - median) for r in residuals)[len(residuals) // 2]
        if mad > 1e-9:
            keep = [(t, p) for t, p, r in zip(times, phases, residuals)
                    if abs(r - median) <= self.outlier_mad * mad]
            if len(keep) >= self.min_samples:
                slope = self._slope([k[0] for k in keep], [k[1] for k in keep])
        return max(-self.max_rate, min(self.max_rate, slope))

    @staticmethod
    def _slope(times: list[float], phases: list[float]) -> float:
        n = len(times)
        mean_t = sum(times) / n
        mean_p = sum(phases) / n
        denom = sum((t - mean_t) ** 2 for t in times)
        if denom <= 1e-12:
            return 0.0
        return sum((t - mean_t) * (p - mean_p) for t, p in zip(times, phases)) / denom
