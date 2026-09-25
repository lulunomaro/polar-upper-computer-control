"""The twin now models the deployment regime rule (goal §22/§24).

``deployment/pnp_bridge.py`` drops the learned correction -- never the trigger -- while the *estimated* ring
rate has stayed below ``static_gate_omega`` for ``static_gate_dwell_s``.  The twin did not model that rule,
so its section 22 "Static" row was scored with corrections the robot never applies (twin 0.543 against
MuJoCo 0.854 in ``evaluation/reports/sim2sim_acceptance.json``).  These tests pin the three properties that
make the new switch usable:

* off by default, and inert while the gate stays open (the world it measures is unchanged);
* on a static target it closes and the *applied* correction is exactly zero;
* on a spinning target it is open once the estimator is warm -- the closed fraction there is the cold start
  every engine (and the node) has, not a rule that fires on spin.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest
import torch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv  # noqa: E402


def _env(spin: float, num_envs: int = 16, seed: int = 3, steps: int = 120, **kw) -> ChainVecEnv:
    gate = {"static_gate_omega": 0.5, "static_gate_dwell_s": 0.2, "static_gate_estimator": "id"}
    cfg = ChainVecCfg(spin_rad_s=(spin, spin), base_lead="ring_track", near_frac=0.0, far_frac=0.0,
                      episode_seconds=(steps + 2) / 100.0, **{**gate, **kw})
    return ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")


def _actions(num_envs: int, dx: float = 0.05) -> np.ndarray:
    action = np.zeros((num_envs, 4), np.float32)
    action[:, 0] = dx
    action[:, 3] = 1.0
    return action


def test_the_gate_is_off_by_default_and_rejects_configs_it_cannot_honour():
    assert ChainVecCfg().static_gate_omega is None
    with pytest.raises(ValueError):
        ChainVecCfg(base_lead="cv", static_gate_omega=0.5)
    with pytest.raises(ValueError):
        ChainVecCfg(static_gate_estimator="naive", static_gate_omega=0.5)
    with pytest.raises(ValueError):
        ChainVecCfg(static_gate_omega=0.0)
    # ...and with the flag off nothing in the step loop allocates the gate's state at all
    env = ChainVecEnv(num_envs=4, cfg=ChainVecCfg(spin_rad_s=(0.0, 0.0), base_lead="ring_track",
                                                 episode_seconds=1.2), seed=1, device="cpu")
    env.reset()
    _info = env.step(_actions(4))[-1]
    assert not hasattr(env, "gate_closed")
    assert _info["gate_closed_rate"] == 0.0, "an unmodelled rule must not report a closure rate"


def test_the_static_gate_drops_the_correction_on_a_static_target():
    env = _env(0.0)
    env.reset()
    action = _actions(env.num_envs)
    info = None
    for _ in range(60):
        info = env.step(action)[-1]
    closed = env.gate_closed
    assert bool(closed.any()), "the gate never closed on a static target"
    # the applied correction is exactly zero wherever it is shut, and exactly the request where it is not
    assert torch.all(env.delta_applied[closed] == 0.0)
    assert torch.allclose(env.delta_applied[~closed][:, 0],
                          torch.full_like(env.delta_applied[~closed][:, 0], 0.05))
    # the metric the eval bundle reads: on a static target the gate is shut most of the episode, but not
    # all of it -- the twin's own PnP noise pops the estimate back above the threshold and restarts the dwell
    assert 0.3 < info["gate_closed_rate"] < 0.95, info["gate_closed_rate"]


def test_the_static_gate_leaves_a_spinning_target_alone():
    env = _env(20.0)
    env.reset()
    action = _actions(env.num_envs)
    for tick in range(120):
        env.step(action)
        if tick < 40:                      # the cold start: no frame has arrived, every engine has it
            continue
        assert not bool(env.gate_closed.any()), f"gate closed at tick {tick} of a 20 rad/s target"
        assert torch.allclose(env.delta_applied, torch.as_tensor(action[:, :3]))


def test_an_open_gate_does_not_perturb_the_world_it_measures():
    """Same seed, same actions, one env with the switch on and a dwell it can never reach."""

    def rollout(gate: bool) -> tuple:
        cfg = ChainVecCfg(spin_rad_s=(20.0, 20.0), base_lead="ring_track", near_frac=0.0, far_frac=0.0,
                          episode_seconds=1.2,
                          static_gate_omega=0.5 if gate else None,
                          static_gate_dwell_s=1.0e9, static_gate_estimator="id")
        env = ChainVecEnv(num_envs=8, cfg=cfg, seed=7, device="cpu")
        obs, _ = env.reset()
        action = _actions(8)
        obs_trace, reward_trace = [obs], []
        for _ in range(100):
            obs, _critic, reward, _term, _trunc, _info = env.step(action)
            obs_trace.append(obs)
            reward_trace.append(reward)
        return np.stack(obs_trace), np.stack(reward_trace)

    gated_obs, gated_reward = rollout(True)
    plain_obs, plain_reward = rollout(False)
    assert np.array_equal(gated_obs, plain_obs)
    assert np.array_equal(gated_reward, plain_reward)


def test_the_dwell_keeps_the_gate_open_through_a_spin_reversal():
    """A reversal really does cross zero for an instant; without the dwell the gate shuts on it (measured on
    the 5 rad/s reversal row: 5.1% of ticks with no dwell against 1.5% with the shipped 0.2 s)."""

    def shut_fraction(dwell: float) -> float:
        env = _env(5.0, num_envs=64, seed=4, steps=400, spin_flip_per_s=1.0,
                   static_gate_dwell_s=dwell)
        env.reset()
        action = _actions(env.num_envs)
        shut = 0
        for _ in range(400):
            env.step(action)
            shut += int(env.gate_closed.sum())
        return shut / (400 * env.num_envs)

    no_dwell, dwell = shut_fraction(0.0), shut_fraction(0.2)
    assert no_dwell > 2.0 * dwell, (no_dwell, dwell)
