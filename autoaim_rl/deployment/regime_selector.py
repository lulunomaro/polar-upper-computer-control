"""Pick the policy by the measured target regime (goal §4/§22, deployment-side rule).

`evaluation/reports/ENSEMBLE_MUJOCO_20260924.md` shows that *averaging* the corrections of two good
policies is worse than either: the corrections point in slightly different directions, so their mean is a
compromise that hits less.  But the same measurements show the seeds are strong in *different* regimes
(`v47_warmfire_s5`: 0.722 static / 0.537 at 10 rad/s; `v46_warmfire_s7`: 0.588 at 20 rad/s against s5's
0.439).  Choosing between them instead of averaging them keeps each one's strength.

The selector estimates the target's spin rate from the observation the actor already receives
(`sin/cos(armor_yaw)` is fields 3-4 of the shared layout) with the shared
`common.estimators.RotationRateEstimator`, then routes the action:

    |omega| <  slow_below_rad_s  -> members[0]   (the static/moderate specialist)
    |omega| >= slow_below_rad_s  -> members[1]   (the fast-spin specialist)

Every member is evaluated on every step so each keeps its own GRU hidden state; only the selected
member's action is used.  Nothing here is simulator-specific: the same class runs in the twin, in the
MuJoCo harness and on the robot.
"""

from __future__ import annotations

import math

import numpy as np

from common.estimators import RotationRateEstimator


class RegimeSelectingPolicy:
    """Two members plus a spin-rate threshold; the members keep their own hidden states."""

    def __init__(self, slow_policy, fast_policy, slow_below_rad_s: float = 6.0,
                 window: int = 10) -> None:
        self.members = [slow_policy, fast_policy]
        self.threshold = float(slow_below_rad_s)
        self._estimate = RotationRateEstimator(window=window, min_samples=3)
        self._t: float | None = None
        self.selections = 0
        self._position_scale = 10.0          # ObsNormalization.pos_scale_m
        self._last_delta = None

    def reset(self) -> None:
        for member in self.members:
            member.reset()
        self._estimate.reset()
        self._t = None
        self.selections = 0

    @property
    def rate(self) -> float:
        return float(self._estimate.rate)

    def _update_rate(self, obs, valid: bool) -> float:
        """Spin rate from the armour-plate facing in the observation (fields 3 and 4).

        Only **fresh frames** feed the estimator.  The plate facing is refreshed at the camera rate and
        repeated on the control steps in between, so sampling it every tick would feed zeros for ~70 % of
        the samples and bias the rate low -- at a 10 rad/s target the estimate would read roughly a third
        of the truth, which is exactly the kind of error that makes a router pick the wrong member.
        """

        if not valid:
            return float(self._estimate.rate)
        sin_yaw, cos_yaw = float(obs[3]), float(obs[4])
        if not (math.isfinite(sin_yaw) and math.isfinite(cos_yaw)):
            return float(self._estimate.rate)
        # one sample per camera frame (30 Hz is the harness cadence); the counter must not saturate with
        # the estimator's window, so it advances with the frames rather than with the sample index
        self._t = 0.0 if self._t is None else self._t + 1.0 / 30.0
        return self._estimate.update(self._t, math.atan2(sin_yaw, cos_yaw))

    def __call__(self, obs, valid):
        rate = self._update_rate(np.asarray(obs, dtype=float), bool(valid))
        # every member runs, so its hidden state stays warm whichever one is selected
        actions = [member(obs, valid) for member in self.members]
        index = 0 if abs(rate) < self.threshold else 1
        self.selections += 1
        self._last_delta = np.asarray(actions[index][0], dtype=float)
        return actions[index]
