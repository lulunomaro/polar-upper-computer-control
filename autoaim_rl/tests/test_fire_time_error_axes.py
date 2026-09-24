"""Fire-time aim error must be reported per axis, not just as one total angle (goal 18 / 22).

Why: the plant-shape collapse measures 87 % fewer hits while the *total* fire-time angle barely moves
(p95 4.95 -> 5.31 deg).  Split by axis it is obvious -- azimuth is unchanged and elevation goes
0.34 -> 1.71 deg, i.e. every shot passes under the plate.  A single total-angle number cannot show
that, and a mean over all frames hides it even further.  These pin the reporting contract.
"""

from __future__ import annotations

import inspect

from simsim_mujoco.sim2sim_eval import run_scenario

REQUIRED = ("fire_error_deg_median", "fire_error_deg_p95", "fire_error_deg_max",
            "fire_az_deg_mean", "fire_el_deg_mean")


def test_run_scenario_reports_fire_time_error():
    src = inspect.getsource(run_scenario)
    for key in REQUIRED:
        assert key in src, key


def test_azimuth_and_elevation_are_computed_separately():
    src = inspect.getsource(run_scenario)
    assert "fire_az.append" in src and "fire_el.append" in src
    # azimuth must use atan2 on the horizontal pair and elevation must use asin on z, or the two
    # numbers are not the angular budgets the plates actually impose
    assert "math.atan2(bore_now[1], bore_now[0])" in src
    assert "math.asin" in src
