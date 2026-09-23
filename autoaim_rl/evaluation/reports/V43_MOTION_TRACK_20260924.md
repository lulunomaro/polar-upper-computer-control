# v43 (motion curriculum on the delivered base): a negative result, and a base x regime interaction

Goal §22's remaining outliers are the two translation rows, and in both the *twin* is the pessimistic
side.  `v36` showed the axis responds to training (motion curriculum, base `ring`: 10.08/10.19 hits per
episode against the delivered artefact's 8.24).  `v43` asked the obvious follow-up: the same motion
curriculum on the **delivered recipe's base** (`ring_track`, plus its jerk penalty and noise schedule).

Strict protocol, `--target_motion random_accel`, each arm on its own base:

| arm | base | motion curriculum | policy hits/ep | its own Δ≡0 | head |
|---|---|---|---|---|---|
| delivered `best_actor` (v38_s7) | ring_track | no | 8.24 | 10.12 | −1.88 |
| **v43_s7** | ring_track | **yes** | **8.39** | 10.40 | **−2.01** |
| v36_s7 | ring | yes | **10.08** | 10.85 | −0.77 |
| v36_s11 | ring | yes | **10.19** | 10.81 | −0.90 |

## What it says

1. **v43 is a negative result**: the motion curriculum on top of `ring_track` buys nothing over the
   delivered artefact (8.39 vs 8.24 hits/episode) and is 1.7 hits behind v36, which used the plainer
   `ring` base.  The head still costs −2.0.
2. **The base interacts with the regime.**  Under random-acceleration translation the *analytic
   references themselves* differ: `ring_track`'s Δ≡0 reads 10.40 while `ring`'s reads 10.81-10.85 --
   the coasting tracker that wins under pure spin (`ring_track` gave the delivered artefact its best
   spin rows) extrapolates ω·flight as if the target kept spinning, which is wrong when the target is
   accelerating in translation.  Training on top of a base cannot repair a systematic base error; it
   only learns to correct the residual the base leaves.
3. Practical consequence for deployment: for a translation-heavy regime the pipeline should use the
   `ring` (or a CV) base, not `ring_track`.  Since the actor's correction is defined relative to the
   base it was trained with, this is a *policy-selection* decision, not a runtime switch: the honest
   options are (a) ship the spin-optimised artefact and accept the translation deficit, (b) ship the
   v36 arm as a translation specialist and select between them by measured target motion, or (c)
   train one arm with a base that is decent in both regimes and re-measure everything.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/eval_checkpoint.py --checkpoint checkpoints/best_actor_v43_motion_track_s7.pt \
    --base_lead ring_track --target_motion random_accel --skip_mujoco \
    --out evaluation/reports/eval_v43_motion_track_s7_ra.json
$PY scripts/eval_checkpoint.py --checkpoint checkpoints/best_actor_v36_motion_s7.pt \
    --base_lead ring --target_motion random_accel --skip_mujoco \
    --out evaluation/reports/eval_v36_motion_s7_ra.json
```
