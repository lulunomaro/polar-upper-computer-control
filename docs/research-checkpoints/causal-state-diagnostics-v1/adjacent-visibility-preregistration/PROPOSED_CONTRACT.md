# Prospective adjacent-board visibility recovery, pending independent design review

This document precedes source implementation or candidate replay. One new
hypothesis only; no thresholds/weights learned from subsequent outcomes.
The previous continuous-Q candidate stays rejected. Base is original T2 model,
original discrete Q, original fire/trajectory and no mixed .eval repair.

## Evidence and uncertainty

The fixed case03 control2.34s has one BLUE complete observation with analytical
fixture projection RMS1.92px. Original predicted full-visible model board2 is a
poor match, while nearer neighbor board3 is excluded by predicted back-facing
geometry. Full prior P and a larger gain cannot establish correct identity.
T1's four legal abrupt-reversal regressions forbid globally reopening hypotheses
from an already invalidated prior, or selecting merely because a single-frame
fit/old-prior proximity looks better. A failure of this prospective rule will be
saved; it will not lead to a threshold scan or automatic broadening.

## Exact staged rule

1. Execute the unchanged T2 correction transactions, including its original trial
   and eligible partial/front-facing alternatives, all from the identical predicted
   prior. Compute exactly the winner T2 would commit. Do not mutate the live model.
2. If that T2 winner is regular, accepted and correction_consistent=true, commit it
   exactly as T2. No additional back-facing trial. Trusted successful operation
   retains the original hard visibility restrictions and all numerical outputs.
3. Recovery eligibility requires ALL: prior.update_count>=10, the actual copied
   prior.correction_consistent=true, original trial regular/accepted with valid
   covariance/fit/motion scores, and T2's chosen regular result currently has
   correction_consistent=false. If acquisition/reinitialization/failure/invalid
   score/prior inconsistency applies, commit exactly the existing T2 result.
   This uses an existing observation-contradiction flag, NOT a calibrated phase
   variance or a new numeric confidence threshold. Current inconsistency alone
   never rejects a measurement, rolls back state or suppresses fire.
4. Let a be the ORIGINAL trial0 anchor board. The only additional possible anchors
   are (a+1)%4 and (a+3)%4. Never add opposite(a+2)%4, never open all back faces.
   Only consider one of these neighbors if neither predicted lightbar is marked
   visible by the unchanged prior geometry and it has not already been tried.
   Require finite, positive-depth predicted endpoints. Choose at most one current
   observed complete armor for this anchor by the same original8coordinate pixel
   least-squares criterion, with original observation-order tie behavior.
5. Start each extra trial on another exact prior copy and force only that anchor.
   Apply the unchanged sorted measurements, EKF/H/R,300px per-coordinate guard,
   state limits, covariance, counters and ordinary recovery code. There are at
   most four distinct board trials total including the original. No future input,
   detector rerun, PnP rerun, GT label or phase oracle is needed.
6. An EXTRA trial is ineligible unless regular accepted, same actually accepted
   observed-lightbar mask as original, valid finite positive-definite covariance,
   finite nonlinear post-fit and prior-motion scores, and final all-observation
   correction_consistent=true. Its forced complete board must be full-visible
   under its FINAL posterior using the unchanged yaw_full_max=70deg geometry;
   both endpoint projections must have positive depth and be finite. The same
   originally observed left/right corners must be used, no mirrored/swapped pixels
   or relabeling the observation to reduce the cost. A hypothesis may cross a wrong
   PRIOR visibility boundary only if current observation correction produces a
   valid front-facing complete board afterward.
7. Compare eligible trials using the unchanged unique strict Pareto rule: lower
   post-fit residual AND lower full prior-P motion cost than original, and unique
   domination over other qualifying alternatives. No sum/weight/new margin. If no
   extra trial qualifies or is uniquely better, commit exactly the original T2
   winner, not a stale prior. Existing partial-trial behavior remains unchanged.
8. Commit the entire chosen transaction atomically (state/P/lifecycle/counters/
   readiness/addition), once. Speculative work never mutates authoritative state.
   No manual assignment of consistency=true, no changed firing code, no new stop-
   firing rule. Existing T2 failsafe and output readiness remain.

Important risk: even with a previously supported prior, the FIRST frame of a legal
abrupt reversal may contradict it. This rule can still choose the wrong branch.
The T1 fixtures must test the entire onset, not only frame183, and can reject it.
Posterior full visibility/fit is a hypothesis check, not proof of physical identity.

## Mandatory prospective unit/fixed-input gates

A. Pure/mechanistic tests for all eligibility combinations; adjacent indices wrap
   0<->3 correctly; opposite anchor cannot be added; no duplicate anchor; maximum4
   total; invalid/nonpositive-depth/back-facing-final/partial-final/different-mask/
   posterior-inconsistent candidates rejected; tied or incomparable front/back-
   symmetric alternatives retain T2; whole commit and no mutation from a rejected
   speculative trial. Existing association unit, recorded17 and lifecycle90 tests.
B. A forced-original-isolation build executes the extra work but commits the exact
   T2 winner. All21 native fields and full model event/state/P outputs must match
   T2 on all seven fixed sensor streams, including low-bit floats. Failure stops
   behavioral attribution. Record exact compiler, native objects and configs.
C. Full existing18 synthetic motion/noise/distortion fixtures,6498frames/6480
   corrections, no renderer/physics. Preserve all original diagnostic assertion
   failures; an exit0 is not accuracy proof. For prior T1 negative-to-positive
   reversal scenarios0,1,3,4: first recovered correct sign no later than original
   T2 frame187; frame185 absolute rate error no worse than T2; readiness181..216
   not reduced. Inspect all frames179..195, not a favorable tail window. Other14
   cases and stable translation/rotation metrics also reported with full denominators.
D. Use the already frozen actual T3B case03 measurement stream as development,
   and all six01/02/04 old+combined streams as historical regressions. These have
   now been examined in the Q round and are NOT unseen holdouts. No PNG inference.
   Compare current T2/isolation/new; retain original T3B reference results separately.
E. Mechanistic target: at2.34s the extra neighboring hypothesis must actually be
   considered from the same T2 prior and satisfy the above checks; report all costs,
   geometry, raw observed pixels and winner whether successful or failed. Model
   board3 is an evaluator expectation from that frozen example, never an actor input.
   If it does not help this demonstrated chain, do not sell unrelated score changes
   as a repair of that mechanism.
F. Full case03 committed-exposure omega RMSE must decrease versus T2 with no lost
   timestamps, tracking outputs or extra reinitializations; each six regression
   streams must not increase omega RMSE beyond1e-9 rad/s arithmetic tolerance.
   Report fixed-horizon, fixed-gauge phase and direction changes under the prior
   REV02 evaluator unchanged, including all missing coverage. All should_shoot
   changes and original shot times remain; no fire-denominator optimization.
G. Physical board identity across all traces remains unqualified (one2.34 frame is
   not an all-track qualification). No offline score alone requests closed-loop
   promotion. Any failing fixture/regression rejects this rule as written. Do not
   loosen70deg,300px,13.2767,prior eligibility, masks or cost dominance afterward.

## Build/run cost and scope

Proposed two serial RobotModel TU builds (candidate/isolation) about20s each,
reusing all wrapper/fire/geometry and math/lifecycle fixture objects. Pure-helper
unit build separately logged. Native baseline objects already exist. Expect14
zero-inference25s-input replays for two new variants across7streams, about3.5min
local CPU, plus bounded math fixtures. Re-link/rerun baseline fixture if compiler
context requires same-condition baseline; do not reuse unlike artifacts as exact.
No rendering, new physics, detector inference, remote/paid service or hardware.
No implementation or performance run until independent contract review completes.
