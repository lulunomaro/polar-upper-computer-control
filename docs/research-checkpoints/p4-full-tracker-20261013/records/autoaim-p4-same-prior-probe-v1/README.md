# Fixed same-prior observation intervention: local negative diagnosis

## Finding

Selecting the unrefined observation only at control13.84s did **not** remove the
subsequent control13.87s lightbar rejection. In both arms the actual algorithm
selected the same association candidate, rejected model lightbar2 and accepted
model lightbars3/4/5. These are internal model indices, not physical target IDs.

The intervention changes the numbers modestly but not this discrete outcome:

|control / exposure (s)|arm|prior omega (rad/s)|posterior omega (rad/s)|accepted lightbars|
|---|---|---:|---:|---|
|13.84 /13.8375|frozen RC identity|5.868563920870333|6.419255022526977|4,5|
|13.84 /13.8375|single original observation|5.868563920870333|6.336939575802649|4,5|
|13.87 /13.8625|frozen RC identity|6.419255022526977|9.25875415350507|3,4,5;2 rejected|
|13.87 /13.8625|single original observation|6.336939575802649|9.21257741605735|3,4,5;2 rejected|

Both remain correction_consistent=false, instance1/basis2 and tracking=true,
should_shoot=false at these two control times. Neither arm is a proposed control
algorithm or a performance improvement.

This directly rejects the proposition that reverting only the immediately prior
13.84s refinement is enough to remove the13.87s rejection under the shared actual
RC history. It does not prove all earlier refinement harmless, separate all noise
from dynamics, or establish that the frame can never be a sufficient cause in a
different prior. The already divergent historical state still needs explanation.
No GT was used in either algorithm input or selection. No new scene, rendering,
detection, firing gate, covariance, threshold or PnP/tracker algorithm changed.

## Identity and same-prior evidence

- Root-approved plan: ../autoaim-p4-same-prior-probe-plan-v1/PLAN.md, SHA
  9b22cf828496e32f80b5229795cf45e390c3c8385ac8dd05a8175f1fdf359a06.
- Pre-run seal1b83cc2983b8990c54f5281e6a28d966aebdd3c2ab20336e8a86bca98efb8846
  locks10412 existing/new inputs. Independent approval is saved separately.
- One new main TU and link:11.4595s and0.5160s; all other algorithm objects,
  configuration and executor/model identities retained exactly. MAIN_ONLY.patch
  is the full source difference. Original main/off-path stripping is byte-equal.
- The fixed source prefix has1388 controls,500 frame payloads including emptyt0,
  and499 positive exposures. Two processes total2776 requests and zero inference.
- Identity stdout is1388×21 raw/typed/IEEE exact to the saved RC prefix. Every
  event's semantic values also match: only the five predeclared wall-cost fields
  differ. Complete state/P, clocks, observation arrays, init tables, ranking and
  actual selection are included. Non-cost event lines are raw-byte exact.
- Intervention history before13.84s is1384×21 plus all complete state/P/clock
  events raw-exact to identity. At13.84, actual predicted full11-state/P/R/camera
  and feature, count/instance/basis/model_prediction are exact. This is not merely
  equal omega or matching posteriors.
- Private addition at this precise pre-correct instant has no separate trace;
  its complete earlier state history and unchanged pre-correct code are retained.
- Exactly one new probe event per arm. The complete original2D/3D and matching
  original immutable init table are selected together only in the intervention.
- Six additional pre-sealed checks establish both target frames' original and
  proposed observations, tables and eligibility remain identical, with only the
  declared selection fields differing at13.84. At13.87, both follow the registered
  normal RC no_change/original_cache route.
- All trials, masks, selected/committed full state/P and all21 control outputs
  remain in raw records and the intervention RESULT. There was no forced winner.
- Identity process10.0718s; intervention9.8397s, each bounded by90s with original
  process-group cancellation/kill/reap behavior. Both exit0. No retries/third arm.

The original RC old-data gate remains REJECT (5/11 passed), and no new image or
closed-loop qualification follows from this diagnostic. The original 11-stream
failure, first-sign versus sustained-recovery distinction and all other failed
candidates remain unchanged.

## Reproduction and external inputs

This directory is a stage record, not a self-contained source/model distribution.
Its PRE_RUN_SEAL requires the referenced original local workspace, actor objects,
configuration, image files and saved raw RC records at the recorded identities.
Use an unused full workspace copy and new output directory for reproduction;
the supplied runners reject existing outputs. They refuse optimized Python.
The recorded two executions are already complete; do not rerun them in place.

Inspection: scripts/compare.py and scripts/verify_target_inputs.py are pure saved
output checkers (the latter writes an exclusive new TARGET_INPUTS_REVIEW.json).
Pure unit entry: python -m unittest discover -s tests -v (14 checks).
Build entry: scripts/build.py, exclusive build-001; run entry scripts/run.py,
explicit identity/single_original arm plus seal and independent approval marker.
The independent review checks saved results without rerunning an actor.
