"""``run_scenario`` can log the launch state of every shot it fires (goal 21 difference report).

Added 2026-09-25 so the two engines' shots can be re-judged by one referee offline: the row-level hit rate
cannot say whether they disagree about aiming or about judging, and the replay probe needs the launch state
to tell them apart.  This pins the hook's contract (one entry per shot, one entry per counted shot).
"""

from __future__ import annotations

from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from simsim_mujoco.sim2sim_eval import BaselinePolicy, run_scenario      # noqa: E402


def test_a_hit_reports_how_far_from_the_plate_centre_it_landed():
    """The shared metric of ENGINE_DIFFERENCE_20260925.md, now also in the section 37 mujoco_eval.json."""

    result = run_scenario(0.0, BaselinePolicy(), seconds=1.2, seed=0, base_lead="ring_track",
                          distance_m=4.703)
    if not result["hits"]:
        assert result["hit_miss_mm_p50"] is None
        return
    assert len(result["hit_miss_mm"]) == result["hits"]
    assert 0.0 <= float(result["hit_miss_mm_p50"]) <= 200.0     # inside the plate, in millimetres
    assert float(result["hit_miss_mm_p90"]) >= float(result["hit_miss_mm_p50"])


def test_every_counted_shot_leaves_a_launch_state_in_the_log():
    log: list = []
    result = run_scenario(0.0, BaselinePolicy(), seconds=0.6, seed=0, base_lead="ring_track",
                          distance_m=4.703, shot_log=log)
    assert result["shots"] > 0, "the baseline fires on a static target"
    assert len(log) == result["shots"]
    for shot in log:
        assert set(shot) == {"t", "muzzle", "yaw", "pitch", "bullet_speed_mps",
                             "plates", "normals", "motion", "engine_hit"}
        # the ring's kinematics travel with the shot so a referee can judge it against the armour at
        # impact time instead of the launch snapshot (goal 21's difference report)
        assert shot["motion"]["kind"] == "ring"
        assert shot["motion"]["params"]["ring_radius_m"] > 0.0
        assert shot["motion"]["t0"] == shot["t"]
        assert len(shot["muzzle"]) == 3
        assert len(shot["plates"]) == len(shot["normals"]) == 4
        assert shot["bullet_speed_mps"] > 0.0
        assert isinstance(shot["engine_hit"], bool)
