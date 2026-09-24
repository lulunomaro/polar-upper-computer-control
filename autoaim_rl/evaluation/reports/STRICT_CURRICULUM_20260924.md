# The strict, threshold-only curriculum run (goal §16, end to end)

§16 says progression must be a *success* criterion, not a step count.  The rule has been implemented and
logging the reason (`by gate` / `by valve`) since 2026-09-23, but every run used the per-stage iteration
valve, so the conformance claim rested on the code rather than on a run that honoured the rule.  `v53` is
that run: `--stage_cap 0` (valve disabled), threshold scale 0.55, one seed, otherwise the current best
recipe.

## Every promotion was earned

```
[rl] curriculum -> stage 1: spin<=0.0 (gate 0.500 vs 0.50 by gate)
[rl] curriculum -> stage 2: spin<=0.0 (gate 0.474 vs 0.47 by gate)
[rl] curriculum -> stage 3: spin<=5.0 (gate 0.451 vs 0.44 by gate)
```

Three promotions, all `by gate`, no valve lines -- and then **no further promotion**: the gate at the
5 rad/s stage hovered around 0.35-0.45 against the 0.4125 threshold for the remaining ~440 iterations.
That stall is the measurement the valve had been hiding: with the valve on, the same recipe "reached
stage 8" in every earlier run.

## The stalled run is still a good arm

Strict protocol, plain distribution: **27.80 hits/episode** with a head contribution of **+0.57** --
third best of anything measured, and its static row (9.35) is close to the balanced arms.

Its per-row hit rates (0/5/10/15/20 rad/s: 0.632 / 0.383 / 0.441 / 0.425 / 0.397) also show something
worth knowing: most of its training happened at **spin <= 5 rad/s**, yet it holds 0.397-0.441 at
10-20 rad/s.  The spinning regime generalises from the low-spin stages, which is why the arm does not
need the curriculum to climb to the top.

## What this means for §16

* The progression rule is now demonstrated end to end: **a run that only advances on its success
  criterion, and stops advancing when it cannot clear one**.
* The published ladder (0.90 / 0.85 / ... / 0.55) is above this recipe's measured per-stage ability
  (≈0.6-0.7 on the static stages, 0.35-0.45 from 5 rad/s up), so a strictly-conforming curriculum needs
  thresholds calibrated to measured capability (or a budget several times longer).  That is a statement
  about the ladder's numbers, not about the rule.
* Corollary, recorded for honesty: every earlier run's "stage 8" was valve-driven.  Their final quality
  was still measured on the evaluation suite (that is what the delivery tables use), but their
  *curriculum* progress cannot be quoted as earned.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/train_recurrent_ppo.py --iterations 500 --num-envs 256 --seed 7 \
    --base_lead ring_track --init_noise_std 0.05 --max_noise_std 0.10 --jerk_penalty 1.0 \
    --far_frac 0.25 --init_fire_logit 1.5 --stage_cap 0 --stage_threshold_scale 0.55 \
    --out evaluation/reports/rl_train_v53_strict_s7.json \
    --checkpoint checkpoints/best_actor_v53_strict_s7.pt
grep 'curriculum -> stage' evaluation/reports/_rl_train_v53_strict_s7.out.log
$PY scripts/eval_checkpoint.py --checkpoint checkpoints/best_actor_v53_strict_s7.pt \
    --base_lead ring_track --skip_mujoco --out evaluation/reports/eval_v53_strict_s7.json
```
