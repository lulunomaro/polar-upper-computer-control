# Delivery decision (2026-09-24): incumbent vs the two warm-trigger candidates

> **Executed 2026-09-24.**  The delivered artefact is now `v47_warmfire_s5`:
> `checkpoints/best_actor.pt` and `exports/actor.onnx` were replaced, the incumbent was preserved as
> `*_incumbent_v38_s7.*`, and the acceptance evidence for the new artefact is being regenerated.  See
> `docs/DELIVERY_NOTE_20260924.md` for the identity, the comparison and the rollback.

One page for the swap decision.  Everything here is measured; the reports behind each number are named.

## The three artefacts

| | incumbent `best_actor.pt` | candidate A `v46_warmfire_s7` | candidate B `v47_warmfire_s5` |
|---|---|---|---|
| recipe | v38: `ring_track` base, cold trigger | + far bucket + warm trigger | same |
| twin hits/episode (plain distribution) | 26.67 | 27.74 | **28.29** |
| head contribution | -0.54 | +0.53 | **+1.08** |
| goal-23 gate | 8/9 (far **-38.7 %**) | **9/9 (far -15.5 %)** | 9/9 (far -19.9 %) |
| MuJoCo rows (far-inclusive, 3 seeds) | n/a (plain only: 0.593/0.424/0.513) | 0.444/0.327/0.683 | 0.625/0.520/0.400 |
| fire logit in MuJoCo, `frac>0` at 10 rad/s | **0.50** (a coin flip) | 0.83 | - |
| sibling seed | dead in MuJoCo (0 shots) | healthy (25.18) | healthy (25.18/27.74/23.16) |
| full `final_verdict.py` bundle | yes (FINAL_VERDICT_best_actor.md) | yes (FINAL_VERDICT_v46_warmfire_s7.md) | yes (FINAL_VERDICT.md) |
| known caveats | static row below its own base; fire channel straddles zero in the other engine | MuJoCo dropout row 0.250 | MuJoCo dropout row 0.250; twin static row 9.70 vs base 10.45 |

Evidence: `V47_WARM_RECIPE_20260924.md` (four-seed table), `V44_FAR_20260924.md`,
`SEED_VARIANCE_20260924.md`, `FINAL_VERDICT*.md`, `robustness_report*.{md,json}`, `eval_ensemble_*.json`.

 ## A fourth arm appeared while this page was being written: `v52_staticprice10_s11`
 
 The regime-specific correction price at strength 10 produced one seed that is the best *balanced* arm so
 far: **28.03 hits/episode** with a static row of **9.83** (against its own Δ≡0 reference of 10.45 and the
 candidate's 9.70), i.e. it gives up 0.26 of total score to recover 2.4 hits on the row every other arm
 loses.  Its sibling seed lands at 26.12 with a static row of 8.76, so the arm is a coin flip like the
 rest; the recipe is cheap to re-run if a balanced arm is wanted.  Details and the mechanism (it is still
 regime-blind, it just shrinks the correction ~25 % overall) are in `STATIC_GATE_20260924.md`.
 
## The option that removes the lottery: the four-member warm ensemble

**Correction (same day, after measuring it in the second engine): the four-member ensemble must not be
shipped as built.**  Two of its members are dead in MuJoCo -- `v46_warmfire_s11` fires 38-44 shots and
hits none, `v47_warmfire_s3` never opens the gate -- while reading 25.18 and 23.10 hits/episode in the
twin, and they drag the ensemble below its best member on every row (MuJoCo 0.458 / 0.329 / 0.292
against `v47_warmfire_s5`'s 0.909 / 0.397 / 0.416 on the corrected harness).  **Members must be screened in the engine that
matters**: `scripts/eval_ensemble_mujoco.py` now prints a KEEP/DROP screen, and the filtered
three-member composition (incumbent + `v47_warmfire_s5` + `v46_warmfire_s7`) is the shippable one:
MuJoCo 0.892 / 0.411 / 0.444 (static worse than the best member, both spin rows better), twin 27.94
hits/episode.  Details in `ENSEMBLE_WARM4_20260924.md`, including the 2026-09-25 re-measurement: the
"ensembles are always dominated" half of this paragraph does not survive the corrected harness -- what is
left is that the delivered single arm is best-or-tied except for a 0.038 deficit on 10 rad/s, which is inside
the sampling noise and is why the single arm still ships.

This also strengthens the case for `v47_warmfire_s5` on its own: it is the only member that is top-tier
in *both* engines (twin 28.29, MuJoCo 0.722 / 0.537 / 0.439).
 
 All four warm-recipe survivors rolled together (`scripts/eval_ensemble.py`, mean correction + majority
 trigger, one hidden state per member) score **27.88 hits/episode** against members at 28.29 / 27.73 /
 25.18 / 23.10 -- 0.41 below the best single seed and above three of four, with no dependence on which
 seed the training run produced.  Goal-23 passes 9/9 in the far-inclusive reading.  Cost: four 21-dim GRU
 actors (~0.4 ms per control step against a 10 ms budget), four hidden states, one combination rule that
 `deployment/pnp_bridge.py` already implements.  Details: `ENSEMBLE_WARM4_20260924.md`.
 
 Recommendation: the ensemble if the deployment can carry four ONNX files; `v47_warmfire_s5` if the
 0.41-point-higher score matters more than the guarantee.
 
 ## Recommendation

**Candidate B (`v47_warmfire_s5`)** if the priority is the best measured policy: highest score, gate 9/9,
head positive, and three living sibling seeds.

**Candidate A (`v46_warmfire_s7`)** if the priority is the far axis: the best far number measured
(-15.5 %), a slightly lower score, and its own complete verdict bundle.

Either way the incumbent should not stay: it fails the far gate, its fire channel crosses zero in the
second engine (the "seeds fire or do not fire" defect), and its sibling seed is dead.

## The swap, and the rollback

```bash
cd D:/claude2/fangzhen/refs/polar-upper-computer-control/autoaim_rl
PY=.venv-isaaclab/Scripts/python.exe
# 0) keep the incumbent recoverable
cp checkpoints/best_actor.pt        checkpoints/best_actor_incumbent_v38_s7.pt
cp exports/actor.onnx               exports/actor_incumbent_v38_s7.onnx
# 1) promote (candidate B shown; substitute A's names for candidate A)
cp checkpoints/best_actor_v47_warmfire_s5.pt checkpoints/best_actor.pt
cp exports/actor_v47_warmfire_s5.onnx        exports/actor.onnx
cp exports/actor_v47_warmfire_s5.json        exports/actor.json
# 2) re-verify the promoted artefact with the full bundle (its own distribution)
$PY scripts/final_verdict.py --checkpoint checkpoints/best_actor.pt --onnx exports/actor.onnx \
    --base_lead ring_track --far_frac 0.25 --mujoco_seconds 6
# 3) deployment path
$PY -m unittest tests.test_phase26_pnp_bridge -v
```

Rollback is step 0 in reverse (`best_actor_incumbent_v38_s7.*`); the incumbent's generated artefacts are
already preserved as `FINAL_VERDICT_best_actor.md`, `eval_best_actor_incumbent.json` and
`oracle_best_actor_incumbent.json`.

## What is still open (unchanged by the swap)

1. **The static row**: every arm loses to its own Δ≡0 there, and three levers have now failed to fix it
   (`--static_frac` v39/v50, the deployment gate before the robust estimator, the soft correction price
   v51).  `v52` (price 10.0) is the last one being measured; the deployment gate is now a *safe* option
   to be validated in shadow mode.
2. **Translation**: the best arm (v36/v49 family) reads 10.08/10.19 on two seeds and 3.27/4.95 on the
   other two, so a translation specialist needs its own seed selection.
3. **Real robot**: goal §27-§30 -- shadow mode, no-fire, live fire and log-based DR calibration.  The
   tooling is in place (`deployment/pnp_bridge.py`, `scripts/calibrate_dr_from_log.py`); the logs and the
   machine are not.
