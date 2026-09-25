"""The closed-loop shape axis: the twin must be able to overshoot, and only on purpose.

Measured motivation (goal 21): the real two-loop PID against the rigid plant overshoots 25.8 % on a
0.2 rad step while the historical twin lag could not overshoot at *any* bandwidth -- a per-step gain
is a fixed-point map.  ``ChainVecCfg.damping_ratio_range`` adds the second-order branch; these tests
pin the three things that make it safe to use: the default is bit-identical to the old model, the
underdamped branch really overshoots (and grows as damping falls), and the new random axis does not
disturb the stream every earlier checkpoint was trained against.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import torch

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv

REPORTS = Path(__file__).resolve().parents[1] / "evaluation" / "reports"


def _step_response(zeta, bandwidth_hz=None, steps=200, dt=0.01):
    cfg = ChainVecCfg(spin_rad_s=(0.0, 0.0), episode_seconds=1.0,
                      damping_ratio_range=(zeta, zeta))
    env = ChainVecEnv(num_envs=1, cfg=cfg, seed=0, device="cpu")
    env.reset()
    with torch.no_grad():
        env.yaw[:] = 0.0
        env.pitch[:] = 0.0
        env.yaw_rate[:] = 0.0
        env.pitch_rate[:] = 0.0
        if bandwidth_hz is not None:
            env.bandwidth_hz[:] = bandwidth_hz
            env.rate_max[:] = 3.0
    target, zero = torch.full((1,), 0.2), torch.zeros(1)
    ys = []
    for _ in range(steps):
        env._close_loop(target, zero, dt)
        ys.append(float(env.yaw[0]))
    return np.array(ys), dt


def test_critical_damping_never_overshoots():
    ys, _ = _step_response(1.0)
    assert ys.max() <= 0.2 + 1e-6
    assert ys[-1] > 0.199                       # and it still gets there


def test_underdamped_branch_overshoots_more_as_damping_falls():
    peaks = []
    for zeta in (1.0, 0.8, 0.6, 0.5, 0.4):
        ys, _ = _step_response(zeta)
        peaks.append((float(ys.max()) - 0.2) / 0.2)
    assert peers_increasing(peaks), peaks
    assert peaks[0] < 0.01                      # zeta = 1: the historical curve
    assert peaks[-1] > 0.2                      # zeta = 0.4 reaches the real axis' 25.8 %


def peers_increasing(values):
    return all(b > a for a, b in zip(values, values[1:]))


def test_the_shape_axis_does_not_move_the_existing_random_stream():
    """Two envs with the same seed and different damping ranges must agree on every other axis."""
    base = ChainVecEnv(num_envs=16, cfg=ChainVecCfg(spin_rad_s=(5.0, 5.0)), seed=11, device="cpu")
    wide = ChainVecEnv(num_envs=16,
                       cfg=ChainVecCfg(spin_rad_s=(5.0, 5.0),
                                       damping_ratio_range=(0.4, 0.9)),
                       seed=11, device="cpu")
    for field in ("spin", "bandwidth_hz", "rate_max", "acc_max", "radius", "distance"):
        if hasattr(base, field):
            a, b = getattr(base, field), getattr(wide, field)
            assert torch.allclose(a, b), field
    assert not torch.allclose(base.damping_ratio, wide.damping_ratio)


def test_damping_range_is_validated():
    for bad in ((0.0, 0.5), (0.5, 2.0), (0.9, 0.4)):
        try:
            ChainVecCfg(damping_ratio_range=bad)
        except ValueError:
            continue
        raise AssertionError("damping_ratio_range must be validated: " + str(bad))


# -- the score files and the document that quotes them -------------------------------------
#
# Measured motivation (2026-09-24/25): PLANT_SHAPE_20260924.md was written with three bad numbers.
# The zeta<1 rows of its twin table were correct but the "total" column had been added up by hand and
# came out ~1 hit/episode too high, which is what turned "the correction head is a liability at every
# shape" into the opposite claim.  A second table quoted azimuth/elevation numbers that no artefact
# contained.  Both defects survived because the document was the only place the totals existed.
# These tests make the document and the artefacts check each other.

_TWIN_HEADER = "| zeta | 0 | 5 | 10 | 15 | 20 |"
_AXIS_HEADER = "| 指令增益 | 自转 | 命中率 | 开火 p95 |"
# the document's gain column is max(1, 0.7/zeta): 1.00 is the historical shape, 1.75 is zeta=0.4
_GAIN_TO_DAMPING = {1.0: "1.0", 1.75: "0.4"}


def _markdown_rows(header: str) -> list[list[str]]:
    lines = (REPORTS / "PLANT_SHAPE_20260924.md").read_text(encoding="utf8").splitlines()
    start = next(i for i, line in enumerate(lines) if line.startswith(header))
    rows = []
    for line in lines[start + 2:]:                     # skip the header and its |---| rule
        if not line.startswith("|"):
            break
        rows.append([c.strip().replace("*", "") for c in line.strip().strip("|").split("|")])
    return rows


def test_the_shape_doc_totals_are_the_row_sums_and_the_artifacts():
    rows = _markdown_rows(_TWIN_HEADER)
    assert len(rows) == 5, rows
    totals = {}
    for cells in rows:
        zeta = cells[0].replace("（基线）", "")
        values = [float(c) for c in cells[1:6]]
        stated = float(cells[6])
        assert abs(sum(values) - stated) < 0.02, (zeta, sum(values), stated)
        payload = json.loads((REPORTS / f"eval_damping_{zeta}.json").read_text(encoding="utf8"))
        from_file = sum(float(v["policy"]["hits_per_episode"]) for v in payload["strict"].values())
        assert abs(from_file - stated) < 0.02, (zeta, from_file, stated)
        totals[zeta] = stated
    for cells in rows:
        zeta = cells[0].replace("（基线）", "")
        if cells[7] == "—":
            continue
        stated_drop = float(cells[7].replace("−", "-").rstrip("%"))
        expected = (totals[zeta] / totals["1.0"] - 1.0) * 100.0
        assert abs(stated_drop - expected) < 0.2, (zeta, stated_drop, expected)


def test_the_doc_axis_split_is_the_artifacts_axis_split():
    """The "every shot passes under the plate" table has to be the artefacts' own numbers.

    The first version quoted 0.49 -> 0.28 deg of azimuth and 0.37 -> 1.74 deg of elevation; no file in
    the repository contains those numbers.  The values the artefacts do carry are the per-seed
    ``fire_az_deg_absmean`` / ``fire_el_deg_absmean`` (about 2.6 deg of azimuth, flat, against
    0.63 -> 1.91 deg of elevation after the 2026-09-25 re-runs (0.58 -> 1.83 before the harness fixes,
    0.63 -> 1.89 after the first re-run and before the frame-loss alignment).  The qualitative claim
    survives; the numbers had to be replaced each time.
    """

    rows = _markdown_rows(_AXIS_HEADER)
    assert len(rows) == 6, rows
    for cells in rows:
        gain, spin = float(cells[0]), float(cells[1])
        payload = json.loads((REPORTS / f"mujoco_loopdamping_{_GAIN_TO_DAMPING[gain]}.json")
                             .read_text(encoding="utf8"))
        scenario = payload["scenarios"][f"spin_{spin:g}_rad_s"]
        seeds = scenario["per_seed"]
        az = float(np.mean([s["fire_az_deg_absmean"] for s in seeds]))
        el = float(np.mean([s["fire_el_deg_absmean"] for s in seeds]))
        # the table is written to two decimals, so anything under half a unit in the last place is
        # rounding rather than a disagreement
        assert abs(float(cells[4]) - az) < 0.006, (gain, spin, cells[4], az)
        assert abs(float(cells[5]) - el) < 0.006, (gain, spin, cells[5], el)
        assert abs(float(cells[2]) - float(scenario["hit_rate"])) < 0.001, (gain, spin, cells[2])
    # the shape, not the exact digits: elevation near 0.6 deg at the delivered gain, near 1.9 deg at the
    # collapsed one, and all three spin rows of a gain within one rounding step of each other
    assert abs(float(rows[0][5]) - 0.63) < 0.01 and abs(float(rows[-1][5]) - 1.91) < 0.01, "the pitch bias story changed shape"
    collapsed = [float(rows[i][5]) for i in (-3, -2, -1)]
    assert max(collapsed) - min(collapsed) <= 0.03, ("the three spin rows must share one bias", collapsed)


def test_the_shape_scores_say_which_shape_they_were_measured_at():
    """A score produced at zeta=0.6 looks exactly like one produced at 1.0 unless the file says so."""

    for zeta in ("1.0", "0.8", "0.6", "0.5", "0.4"):
        payload = json.loads((REPORTS / f"eval_damping_{zeta}.json").read_text(encoding="utf8"))
        scored = payload["scored_with"]
        assert "damping_ratio_range" in scored, (zeta, sorted(scored))
        lo, hi = (float(v) for v in scored["damping_ratio_range"])
        assert abs(lo - float(zeta)) < 1e-9 and abs(hi - float(zeta)) < 1e-9, (zeta, scored)
    source = (Path(__file__).resolve().parents[1] / "scripts" / "eval_checkpoint.py"
              ).read_text(encoding="utf8")
    assert "damping_ratio_range" in source, "regenerating must not drop the identity"
