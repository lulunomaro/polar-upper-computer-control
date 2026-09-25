"""The ring tracker's rate is a phase change per *camera frame* (goal §3/§22).

Both the twin (``ChainVecEnv._base_lead``) and the deployment bridge rebuilt the analytic ``ring_track``
base, and both divided the phase that a whole camera frame had moved by **one control tick**, while
re-blending the rate on every tick.  On a *static* target the twin then read |omega| = 1.83 rad/s against the
MuJoCo harness's 0.67 on the same noise, so the ring lead was over-rotated by up to 1.2 rad at 9.6 m -- 0.3 m
of aim error against a 0.135 m plate.  That is the section 22 Static row's -0.311 gap, and it made the twin
and the independent engine answer different questions about the same policy.

The second defect only showed up once the first was fixed: the phase reference was *coasted* before
differencing, so ``omega_meas`` was an innovation and the 0.5 blend converged to half the true rate.
``ChainVecCfg.ring_track_frame_dt=False`` keeps the old form alive so the artefacts scored with it stay
reproducible; the numbers are in docs/RING_TRACK_RATE_20260925.md.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv      # noqa: E402


def _env(spin: float, *, frame_dt: bool, steps: int = 60, num_envs: int = 32, seed: int = 3):
    cfg = ChainVecCfg(episode_seconds=steps / ChainVecCfg().control_hz, base_lead="ring_track",
                      near_frac=0.0, far_frac=0.25, spin_rad_s=(spin, spin),
                      ring_track_frame_dt=frame_dt)
    env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
    env.reset()
    return env


def _drive(env, steps: int = 60) -> float:
    """Zero action, always fire: only the tracker is under test.  Returns mean |omega|."""

    action = np.zeros((env.num_envs, 4), np.float32)
    action[:, 3] = 1.0
    seen = []
    for _ in range(steps):
        env.step(action)
        seen.append(float(env.trk_omega.abs().mean()))
    return float(np.mean(seen))


def test_a_static_target_reads_as_still_under_the_frame_form():
    """Measured 2026-09-25 (32 envs x 60 steps, seed 3): frame 0.781 rad/s, tick 1.616."""

    frame = _drive(_env(0.0, frame_dt=True))
    tick = _drive(_env(0.0, frame_dt=False))
    assert frame < 1.2, frame
    assert tick > 1.4, tick
    assert frame < 0.75 * tick, (frame, tick)


def test_the_frame_form_recovers_a_slow_spin():
    """At 5 rad/s (32 envs x 60 steps, seed 3): frame 4.436 against the old form's 6.087."""

    frame = _drive(_env(5.0, frame_dt=True))
    tick = _drive(_env(5.0, frame_dt=False))
    assert abs(frame - 5.0) < 1.2, frame
    assert abs(frame - 5.0) < abs(tick - 5.0), (frame, tick)


def test_the_tracker_is_per_episode_state():
    """A reset must clear the tracker: otherwise the first fresh frame of an episode differences its phase
    against the previous episode's clock and the rate spikes once per reset."""

    env = _env(10.0, frame_dt=True, steps=40, num_envs=8, seed=5)
    _drive(env, steps=12)
    assert hasattr(env, "trk_phase")
    live = [i for i in range(env.num_envs) if bool(env.trk_init[i])]
    assert live, "no environment in this seed ever saw a plate"
    env.reset(env_ids=torch.tensor([live[0]]))
    assert not bool(env.trk_init[live[0]])
    assert float(env.trk_omega[live[0]]) == 0.0
    if len(live) > 1:                       # the environments that were not reset keep their tracker
        assert bool(env.trk_init[live[1]])
