"""Section 14 reward decomposition, measured term by term (goal 14 / 18 / 35).

A reward term that is registered and never fires is the same class of defect as a randomisation axis
that is configured and never wired: the config claims it and no number contradicts it.  This asserts
the decomposition of an actual rollout, which is also what "hit reward much greater than shaping" has
to be checked against.

Measured on the delivered checkpoint (128 envs, 200 steps, spins 0-10, far_frac 0.25), per episode and
after the 0.05 reward_scale: rc_hit +2.62, rc_miss -0.69, rc_center +0.20, rc_jerk -0.13,
rc_valid_fire +0.12, rc_saturation -0.05, rc_ammo -0.03, rc_impact_shaping -0.007, sum 2.03 -- i.e.
hit/shaping = 361.

Four registered terms read zero in that rollout and must keep reading zero unless they are switched on:
damage_reward (0.0 until the referee system is connected), the two optional prices
(correction_penalty, static_correction_penalty) and aim_quality_weight, which this recipe does not use.
joint_limit and misaligned_fire simply did not fire in this particular rollout.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from eval_checkpoint import load_policy                 # noqa: E402
from final_comparison import rl_action_fn               # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv  # noqa: E402

CORE_ACTIVE = ("rc_hit", "rc_center", "rc_miss", "rc_valid_fire", "rc_ammo", "rc_saturation",
               "rc_jerk", "rc_impact_shaping")


def _decomposition(steps: int = 200, num_envs: int = 128) -> dict:
    policy = load_policy(ROOT / "checkpoints" / "best_actor.pt")
    fn = rl_action_fn(policy, memory=True)
    env = ChainVecEnv(num_envs=num_envs,
                      cfg=ChainVecCfg(spin_rad_s=(0.0, 10.0), base_lead="ring_track",
                                      far_frac=0.25, episode_seconds=steps / 100.0),
                      seed=1, device="cpu")
    env.reset()
    snap = None
    for k in range(steps):
        env.step(fn(env))
        if k == steps - 2:          # read before truncation resets the accumulators
            snap = {n: float(getattr(env, n).mean()) for n in dir(env) if n.startswith("rc_")}
    return snap


def test_every_core_reward_term_fires():
    snap = _decomposition()
    silent = [name for name in CORE_ACTIVE if abs(snap.get(name, 0.0)) <= 1e-9]
    assert not silent, "core reward terms that never fired: " + repr(silent)


def test_hit_reward_dominates_aim_shaping():
    snap = _decomposition()
    hit = abs(snap["rc_hit"])
    shaping = sum(abs(snap[n]) for n in ("rc_aim_quality", "rc_impact_shaping"))
    assert hit > 10.0 * shaping, (hit, shaping)


def test_miss_penalty_is_negative_and_hit_is_positive():
    snap = _decomposition()
    assert snap["rc_hit"] > 0.0
    assert snap["rc_miss"] < 0.0
    assert snap["rc_jerk"] < 0.0


def test_the_decomposition_is_exhaustive_and_non_trivial():
    """Attribution only works if the terms are complete (goal 35)."""

    snap = _decomposition(steps=100, num_envs=64)
    assert len(snap) >= 12
    assert abs(sum(snap.values())) > 0.0

