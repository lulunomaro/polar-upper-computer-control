"""The training reference and the deployment reference have to be the same numbers (goal §3/§8).

``ChainVecEnv`` computes the gimbal reference from the closed-form low-angle ballistic solution; the
harness and the deployment bridge hand the same hit point to ``ballistic/solver.py``, which keeps
``polish=False`` when drag is zero -- and *every* production construction of the solver uses
``drag_per_s=0.0`` (configs/ballistic.yaml keeps the coefficient at 0.0 for V1).  In that case the solver's
own docstring says the closed form is exact, so the two must agree.

Until 2026-09-26 that equality was guaranteed by inspection: the closed form was inline inside ``step()``.
It is now ``attack...ballistic_reference()`` and this test compares it against the shared solver over a
range of geometries and bullet speeds.  If someone turns drag on, or flips ``polish``, or edits one of the
two formulas, this fails instead of silently training the actor against one reference and flying the robot
with another.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from ballistic.solver import BallisticSolver                                  # noqa: E402
from gimbal_lab.envs.chain_vec_env import ballistic_reference                 # noqa: E402

GEOMETRIES = [(rho, dz, v)
              for rho in (0.45, 1.0, 1.755, 3.0, 4.703, 7.0, 9.612, 11.145, 14.0)
              for dz in (-1.2, -0.35, 0.0, 0.25, 0.9)
              for v in (18.0, 23.8, 25.0, 26.3)]


def test_the_closed_form_matches_the_shared_solver_inside_the_envelope():
    solver = BallisticSolver(muzzle_offset_m=0.0)
    worst = 0.0
    refused = 0
    for rho, dz, v in GEOMETRIES:
        import torch

        # float64 so this compares the *formulas*; production runs float32, which costs a separate
        # ~1e-6 rad of precision and is not what this test is about
        pitch, reachable = ballistic_reference(torch.tensor([rho], dtype=torch.float64),
                                               torch.tensor([dz], dtype=torch.float64),
                                               torch.tensor([v], dtype=torch.float64))
        solution = solver.solve(np.array([rho, 0.0, dz]), v, muzzle_position=np.zeros(3))
        if not solution.valid:
            # The solver refuses geometries outside its envelope -- closer than min_range_m = 0.30, past
            # max_range_m, or a pitch past max_pitch_rad = 1.20 -- and the twin's closed form has no such
            # guard: it only clamps to reachability.  That is a *known, measured* difference, not one this
            # test can wish away: 1.7 % of the twin's training env-steps sit inside 0.30 m (5.4 % in the
            # point-blank bucket, 7.9 % in the near bucket).  The deployment side now holds the last valid
            # aim instead of publishing the refused pair (docs/REFERENCE_PARITY_20260926.md).
            assert solution.reason in ("too_close", "out_of_range", "pitch_limit",
                                       "unreachable_at_this_speed"), (rho, dz, v, solution.reason)
            refused += 1
            continue
        assert bool(reachable[0]), (rho, dz, v)
        worst = max(worst, abs(float(pitch[0]) - float(solution.pitch)))
    assert worst < 1e-9, worst
    assert refused > 0, "the envelope cases have to be exercised"


def test_drag_and_polish_stay_off_in_the_production_solver():
    """The equality above only holds while drag is zero; the V1 config and every caller say so."""

    import yaml

    cfg = yaml.safe_load((ROOT / "configs" / "ballistic.yaml").read_text(encoding="utf8"))
    assert float(cfg["drag_coefficient_per_s"]["nominal"]) == 0.0
    src = "".join(p.read_text(encoding="utf8") for p in
                  (ROOT / "simsim_mujoco" / "sim2sim_eval.py", ROOT / "deployment" / "pnp_bridge.py"))
    assert "drag_per_s=" not in src, "a caller enabled drag: retrain, the reference changes"
    assert "polish=True" not in src
