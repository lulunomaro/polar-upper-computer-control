# Stage T1: finite alternative-association transactions

Status: prospective candidate contract, frozen before evaluating candidate behavior. This is a new association policy, not a bugfix to the accepted output-only posterior guard. Source base: frozen combined 079a. The previous association-shadow-audit and its negative conclusions remain unchanged.

## Causal hypothesis

At an established track, predicted full-visibility can exclude the detector-supported board, leaving a distant anchor. Sequential EKF correction then mutates state/covariance before output-only guard rejection; the resulting displaced prior can make the following frame reject every lightbar and reinitialize. Raw prior-pixel disagreement alone also marks legitimate reversal corrections, and translation-invariant shape confirmation missed the two established onsets.

A finite alternative-anchor correction might resolve some of these frames without rejecting a current observation or freezing legitimate motion. It is not assumed successful.

## Candidate rule, no threshold search

- Retain the existing original anchor selection, existing observation order, per-lightbar update, 300px limit, bounds, initialization and all-rejected reinitialization, and posterior output guard.
- Only established models are eligible, using the existing ten-correction maturity boundary (update_count >= 10). Acquisition otherwise follows the original code exactly.
- Evaluate the original correction on a value-copy transaction. If it reinitializes, has no original anchor, or cannot produce a finite regular correction, preserve the original result. No rollback-to-stale-state policy is introduced.
- For each predicted board which is not full-visible but still satisfies the existing partial/front-facing geometry, form at most one alternate anchor by choosing the current observed armor with minimum original eight-coordinate prior error for that board. Maximum four total board hypotheses. No ground truth or future observation enters this choice.
- Start every trial from the exact same pre-correction state/covariance and camera/observations. Run the unchanged lightbar-assignment and sequential EKF update, forced only to that trial anchor.
- Compare only regular-update trials accepting exactly the same observed-lightbar mask as the original, so a candidate cannot win by dropping difficult measurements. Invalid numerical evaluations are ineligible.
- Trial fit cost is the sum of final nonlinear pixel squared residuals of all actually accepted observed lightbars divided by the existing R. Trial motion cost is the full prior-covariance quadratic norm of the state change, with angle difference normalized; use a stable positive-definite solve, never the covariance inverse or a fitted weight.
- Substitute an alternative only if it strictly improves both fit cost and motion cost over the original, and a unique alternative dominates every other qualifying alternative in both dimensions. If there is no unique choice, preserve the original result. No weighted sum, new pixel threshold, changed 70-degree boundary, posterior-threshold rollback, or acceptance of back-facing hypotheses.
- Commit exactly one complete transaction: posterior state/covariance, update count, lifecycle, readiness and addition. No speculative transaction updates the live model. A substituted hypothesis still passes the existing output guard normally; guard failure does not itself trigger selection.

## Required fixed-input checks

1. Known combined 4.95 and 6.59s onsets: report selected alternative, costs, state/velocity, original subsequent resets and new behavior, never assume score improvement.
2. All twelve original dynamic observation streams, fixed camera/exposure, no feedback or rerender. Candidate outputs may change; validate all unchanged interfaces and list behavioral differences.
3. Existing 18 synthetic motion/noise cases: 6498 frames / 6480 corrections. Report state accuracy and readiness relative to the unchanged baseline, including noise-free legitimate reversal frame185 which raw-only falsely flagged. Keep gauge-relative labels separate from real-image truth.
4. Existing recorded initial-association, partial stray-lightbar rejection, empty observation and 500px reacquisition/lifecycle controls.
5. Mechanistic tests: transaction isolation, original-path exact preservation when ineligible/unselected, same accepted-mask comparisons, unique Pareto selection, angle wrapping, invalid/ill-conditioned covariance, maximum bounded hypotheses, whole-transaction commitment.

## First-stage completion and follow-on

Produce actual C++ candidate, unit checks, fixed-input comparisons and independent review before closed-loop evaluation. A failed candidate remains recorded; identify a specific causal reason and, if justified within the user's repair request, preregister a bounded revision rather than silently stopping or searching thresholds. No production deployment, main merge, paid service, user Codex, hardware, or frozen-source edits. New files and builds live only in this directory. CPU work is low priority and sequential.
