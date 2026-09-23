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

 ## The controlled 2x2 (same arm family, base and motion training crossed)
 
 Every cell below is the strict protocol (3 eval seeds x 128 envs x 200 steps) on the arm's own base.
 "spin" = the default distribution the delivery is judged on, "translation" = `--target_motion
 random_accel`.
 
 | arm | base | motion curriculum | spin hits/ep | head (spin) | translation hits/ep | head (translation) |
 |---|---|---|---|---|---|---|
 | `v30_smooth_s7` | ring | no | 25.78 | +0.55 | **7.42** | -2.51 |
 | `v36_motion_s7` | ring | **yes** | 25.22 | -0.09 | **10.08** | -0.77 |
 | delivered `v38_s7` | ring_track | no | **26.67** | -0.54 | 8.24 | -1.88 |
 | `v43_motion_track_s7` | ring_track | **yes** | 23.31 | -3.90 | 8.39 | -2.01 |
 
 On the `ring` base the motion curriculum is a clear win: translation 7.42 -> **10.08** hits/episode and
 the head's deficit shrinks from -2.51 to -0.77, for 0.56 hits of spin.  On the `ring_track` base the
 same curriculum buys **0.15** hits of translation and costs **3.36** hits of spin, and the head
 deficit stays at -2.0.  That is the controlled version of the earlier claim, which had compared v36
 against the delivered artefact (different base) instead of against its own base-mate v30.
 
 ## The second seed collapsed -- a training failure worth recording
 
 `v43_s11` is not "a bit worse": its strict eval reads **2.32 hits/episode** on the clean spin
 distribution (0.094/0.084/0.093/0.099/0.096) against its own Δ≡0 reference of 27.21, and 0.92
 hits/episode under random-acceleration translation.  The policy barely hits anything in either
 regime, i.e. that training run failed rather than merely underperforming.
 
 It is **not** a general "seed 11" effect: `v36_s11` (ring + motion) scores 23.08 hits/episode clean,
 and `v40_s11` (constant-acceleration training) scores 10.20 hits/episode in its own distribution --
 both healthy.  The collapse is specific to this configuration (motion curriculum on `ring_track`),
 which is a second reason not to build on v43.  It is also why every arm in this report carries a
 strict two-seed eval: the training-time probe would not have shown it.
 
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
 
    Concretely, with the numbers above: (b) is now the best-supported option.  `v36_motion_s7` is
    within 1.5 hits of the delivered artefact on spin (25.22 vs 26.67, head -0.09 vs -0.54) and 1.8
    hits *better* on translation (10.08 vs 8.24); the delivered artefact keeps the edge in the pure-spin
    regimes the §22 table is built on (26.67 vs 25.22) and in the MuJoCo rows measured so far.

## Reproduce

 ```bash
 PY=.venv-isaaclab/Scripts/python.exe
 # translation rows of the 2x2
 $PY scripts/eval_checkpoint.py --checkpoint checkpoints/best_actor_v43_motion_track_s7.pt \
     --base_lead ring_track --target_motion random_accel --skip_mujoco \
     --out evaluation/reports/eval_v43_motion_track_s7_ra.json
 $PY scripts/eval_checkpoint.py --checkpoint checkpoints/best_actor_v36_motion_s7.pt \
     --base_lead ring --target_motion random_accel --skip_mujoco \
     --out evaluation/reports/eval_v36_motion_s7_ra.json
 $PY scripts/eval_checkpoint.py --checkpoint checkpoints/best_actor_v30_smooth_s7.pt \
     --base_lead ring --target_motion random_accel --skip_mujoco \
     --out evaluation/reports/eval_v30_smooth_s7_ra.json
 # spin rows of the same arms
 $PY scripts/eval_checkpoint.py --checkpoint checkpoints/best_actor_v43_motion_track_s7.pt \
     --base_lead ring_track --skip_mujoco --out evaluation/reports/eval_v43_motion_track_s7.json
 $PY scripts/eval_checkpoint.py --checkpoint checkpoints/best_actor_v36_motion_s7.pt \
     --base_lead ring --skip_mujoco --out evaluation/reports/eval_v36_motion_s7.json
 ```
