# Independent cross-basis evaluation, version 1

This is a new offline diagnostic contract, before computing its error aggregates. It does not change the observation-conditioned candidate, the previous evaluation, its failed promotion decision, or any frozen run. All seven existing streams are already seen research data. No inference, renderer, new actor execution or new algorithm permission is involved.

## Source facts and identity boundary

The frozen causal State::initialized() increments basis only after RobotModel::init succeeds. Speculative init events are not separately emitted, but their entire state can be committed and model_correction_commit carries the new basis/reason. In development03 the candidate commits basis2 at control8.53s / exposure8.525s, reason reinit_zero_accepted_corrections, count0, omega0 and reinitialized P/radii/center. This is an internal reinitialization within the same instance, not an exact quarter-turn coordinate transformation. The previous accepted_initializations count only counted standalone events. It must not be described as all actual reinitializations. Unchanged outer tracking bits do not imply no internal reset, nor does this reset alone prove externally lost tracking.

Count all committed instance/basis transitions, standalone successful initialization, reset reasons, counts and timestamps. Never count rejected speculative trial resets as authoritative resets. Recover state from committed full_model_state, with the corresponding commit and exposure, not a speculative trial.

Physical plate identity cannot be recovered uniquely from these logs after a fresh PnP initialization: no persistent physical plate identifier is observed, initialization chooses a current widest observed board and sets equal radii, and the target has at least opposite-board symmetry. A phase change near pi is not proof of a pure gauge change. The old fixed-initialization gauge remains valid only within its original mapped basis, with all unavailable rows retained. Do not invent k at a reset, fit a continuous offset, or use future/GT identity to bridge it. Report initial discrete choices and ambiguity margins from the existing record, without renaming them certified physical labels.

## Two separate questions

1. Labeled phase/identity continuity remains unqualified across the internal reinitialization. Existing fixed-gauge values and their missing coverage stay unchanged. No new metric retroactively passes the old gate.
2. Unlabeled complete physical geometry can still be evaluated at every available model state without requiring a plate name. This answers where the whole predicted four-board robot is, rather than whether a permanently named plate was identified. It cannot certify identity continuity or hits.

## Fixed denominators and times

A. All original T2 committed genre4 exposures, paired to candidate at exactly the same exposure. Preserve missing/extra rows and standalone initialization separately. Include all committed updates, including internally reinitialized count0 states and inconsistent/unready states. No should_shoot or favorable-visibility conditioning.
B. All original T2 fire_horizon controls with genre4, four input points and a nonempty ordinary-iteration record, using the already registered target time: t_future = model_ns + round((increment + iterations[-1].time_in)*1e9). Validate increment=(control_ns-model_ns)/1e9+0.04. Both variants predict to exactly this target time from their own recorded current committed model state. Reconstruct all four latent model boards even when the controller temporarily emits a one-point fallback; keep a separate controller_full_four/fallback flag. Do not conflate a latent-state error with the controller's actual command error. Missing or nonfinite state is an explicit unavailable row, never silently removed. Report availability by variant and common denominator.
C. Separately evaluate recorded actual ordinary-iteration four-point geometry at its own original recorded horizon, without choosing a more favorable iteration or flight time. No mutation or re-solving. An intercept_used row has no logged final center-intercept horizon, so final-command geometry is explicitly unavailable; retain it in counts. A one-point fallback is not promoted to a four-board estimate. Compare denominators, fallback/direct/boundary/intercept branch counts and all original shot decision times. This descriptive own-horizon diagnostic is not substituted for paired B.

## Geometry, units and matching

The original State::transition uses constant center velocity and angular rate. Reconstruct board centers with the exact source ordering and alternating radius/height formula. Reconstruct the original +15-degree outward tilted plane using the source RobotSolution geometry. Validate these reconstructions against logged fire input points and ordinary iteration points when the original four-point path is available; report maximum numerical disagreement before trusting accuracy metrics.

Transform from source odometry to world using the original own yaw-origin pose carried by the requests, not a GT-fitted alignment. Verify the source coordinate conversion against the frozen wrapper. Truth is the frozen motion_spec/plate_states at the exact integer target time, used only in this evaluator. No new model/scene parameter is fit.

Primary geometry metric is equal-mass one-to-one four-center RMS distance in metres: enumerate all 24 bijections, minimize the sum of all FOUR center squared distances, divide by four, square-root. Every model and physical board is used exactly once; no independent nearest choice for the selected/easiest plate, no visibility/shot exclusion, no phase-only modulo shortcut. Also report symmetric center-set Hausdorff distance, worst board distance under the same bijection, each of the four distances, and matching cost gap/ties. This is an explicitly unlabeled set distance. Permutation invariance is intentional; it is never called recovered labeled phase. Pure relabelings must score identically, so they cannot create an improvement.

To retain geometry beyond centers, report outward-normal angular error and unordered rectangular-corner Hausdorff distance under that SAME center-bijection. No second GT-optimized normal/corner assignment. Source endpoints use original .135m x .056m landmarks. These endpoints describe the estimator's board geometry, not a redefined physical collision box or hit rule. The corresponding truth landmarks use the existing physical plane orientation and the same nominal landmark dimensions. Report center translation bias and predicted radii/heights separately; a pi/2 phase-only relabel without the required alternating geometry transform is not treated as equivalent when radii/heights differ.

All equal-cost bijection ties use lexicographic order only for diagnostic row storage, and report the tie set; do not infer identity from it. No thresholds/weights are tuned from result values. Numerical comparisons use 1e-9m reconstruction tolerance (double/trigonometric round-off check, not an accuracy gate); physical errors are retained without clipping.

## Mechanism tests before aggregates

- Identity geometry is zero; arbitrary board index permutations leave all primary metrics unchanged.
- Common translation yields its norm for all four boards, and cannot be hidden by matching.
- Equal-radius/equal-height quarter-turn symmetry is zero set error while fixed-label error remains nonzero; disclose the difference.
- Unequal radii/alternating heights under theta-only pi/2 produce nonzero error. The mathematically equivalent simultaneous phase/radius/height/center relabel preserves the full set.
- Duplicate/collapsed predictions cannot all match the same truth board; bijective error and Hausdorff expose it.
- Incorrect normals with the same centers are not hidden by zero center error.
- Nonfinite values and missing state are unavailable, not zero.
- Initialization followed by authoritative internal init increments reset count; rejected speculative init does not. Wrapped angle +/-2pi without init does not reset the lifecycle.
- Source reconstruction agrees with committed state and logged four-point prediction before reporting GT aggregates.

## Reporting and stop condition

Report all seven streams; baseline/candidate paired RMSE of per-row four-center distances, p95, max, sample counts and pre/post-reset strata fixed by the actual lifecycle timestamp. Preserve all original shot times and branch availability, regardless of candidate shooting intent. No closed-loop score or performance claim is produced. The old candidate remains rejected under its original registration; this diagnostic may establish whether physical prediction geometry improved, worsened or remains ambiguous, and separately whether missing labeled identity is repairable from existing records. Freeze contract, script/tests and source/input identities before the first aggregate computation. Any reconstruction mismatch blocks error interpretation, is retained, and requires a separately documented evaluator correction rather than changing the candidate.

## Pre-aggregate amendment: temporal matching accountability

For every paired exposure and fixed-horizon row, retain the complete optimal-bijection tie set, chosen lexicographic permutation, second-best cost gap and whether that permutation changed since the immediately previous evaluated row. Report changes within a basis separately from changes across authoritative reset boundaries. No row is removed because matching is ambiguous or changes.

Add a distinct fixed-segment diagnostic. For each variant's actual basis, choose the center-bijection once at its earliest recorded committed state and exact exposure (before later forecast errors are read), retaining all costs/ties and anchor state/time. Keep this bijection fixed for every later exposure and forecast in that basis; report all four distances, their RMS/max and normal/corner errors. If an anchor is missing, explicitly mark the segment metric unavailable. This locally anchored metric is not certified permanent plate identity, is not compared as a new global fixed-gauge phase result and does not bridge a reset. Choosing a new local diagnostic anchor after an init never fills the original fixed-phase coverage or passes its gate. Report per-basis results and cumulative results with the number of independent anchors, so improvements cannot be silently attributed to re-anchoring.
