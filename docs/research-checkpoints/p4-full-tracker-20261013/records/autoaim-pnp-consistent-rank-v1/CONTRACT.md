# P3 constrained-objective IPPE ranking, proposed before implementation

Prerequisite: independent acceptance of the P2 negative evidence and the full
18,586-call unmodified-source trace. P2 remains failed and frozen. Trace indicates
most of the 159 angular regressions already have a worse selected raw IPPE pose;
120 have another original-filter-eligible branch closer to the offline reference.
This reference fact motivates a hypothesis, never an online branch label.

## Mechanism and scope

Original behavior ranks raw IPPE errors, then modifies only that winner to enforce
roll=0/fixed-pitch configuration and perform its existing yaw search. Proposed
behavior evaluates the SAME existing constrained optimization for every original-
filter-eligible IPPE branch (at most two), then ranks their final original sum-of-
four-Euclidean-pixel-distances objective. This objective matches the poses actually
returned. Raw OpenCV error remains diagnostic, not mixed numerically with that cost.
No GT, previous output, scenario identity, timing curve, calibration change, new
pixel threshold or physical pitch prior enters ranking.

Retain the original positive-depth/front-facing/pitch filters, shape/ID dimensions,
config fixed-pitch flags, branch initial translation/yaw/pitch and zero-roll rule.
Preserve original 61-point +/-30 degree yaw grid, 1 degree step, two neighboring
cost calls used ONLY for interpolation, denominator+1e-9, and optional64th
interpolated trial acceptance. Do not select either neighboring point directly,
clamp/change the interpolation or add optimization iterations. Original input order
breaks exact final-cost ties deterministically (strict improvement replaces winner).
No valid raw branch still returns original failure. A single branch must reproduce
legacy optimization exactly. More than two eligible branches, nonfinite/invalid
cost or geometry, or an exception in an additional trial falls back to the complete
legacy optimized winner. If legacy itself fails/throws, preserve that outcome for
outer transaction handling; do not fabricate a replacement. No new confidence gate.

## Explicit four-way offline comparison

Two pixel inputs: original corners (rank-only) and frozen P1 corners (P1+rank).
Two source modes: execute new trials but force complete legacy-winner return, or
return the new constrained-cost winner. Thus no-corner-change frames may change
3D in both new-ranking variants; that is the explicit rank-only effect. Their 2D
stays original. This is different from P2's no-change bypass and is not hidden.

Each frame uses isolated fresh original PoseEstimator state, full vector/image and
unchanged outpost behavior. The previous original/fresh equality covers legacy
only; new ranking's outpost consequences remain exposed. Both original/pixel modes
run on every frame. An outer whole-frame domain/coverage check preserves exact
original input 2D AND recorded3D if a changed pixel observation is rejected, an
original accepted observation disappears, output labels/IDs are invalid, or final
geometry is nonfinite/nonunit/nonpositive-camera-depth. New acceptance is separately
reported. For rank-only, unchanged 2D does not suppress a valid ranking change.
Any forced-original run executes all branch trials but must return P2 original or
P2 raw-proposed 3D exactly as appropriate; if it fails, stop new performance claims.

## Gates and evaluation

Keep the same full11-stream inputs and fixed original P1 diagnostic mapping; all
9,293 target2D /9,289 original accepted targets remain explicit. Report rank-only
and P1+rank separately against the original archived baseline, plus their paired
relationship to failed P2. Same per-stream center RMS and outward-normal RMS gate,
1e-9 m/rad roundoff allowance, unchanged original acceptance coverage, all p95/max,
signed position/yaw/pitch, original time/view-angle/refinement strata and newly
accepted cases. Additionally require no per-stream normal-error maximum increase
against original (1e-9 rad roundoff allowance), motivated by P2's safety-relevant
large pose tails; this stricter gate is frozen before results. Neither variant can
hide a tail failure behind means, acceptance changes or GT rematching.

Qualifying these PnP-only gates does not qualify tracking/closed-loop or real images.
If either variant fails, preserve complete results; do not tune rank tolerances,
filters, ROI, noise, geometry or optimizer to the corpus. Next decision goes to root.

## Implementation, tests and budget

Factor the original constraint/yaw optimization into a bounded reusable operation;
legacy-winner path must be bit-exact, not tolerance-based. Keep the old source file
and failed P2 identities. Mechanical selector tests cover zero/one/two branch cases,
post-cost order reversal, ties, NaN/Inf, invalid geometry, exception/fallback and
forced-original return. Synthetic known-geometry tests may use forward projection
for mechanism only, with explicit expected axes and coverage, not fitted thresholds.

Compile at most two PnP TUs (candidate/forced-original) and a small common wrapper,
reusing frozen original non-PnP objects. One worker, no detector/renderer; decode one
archived image per frame per executable, compute original and P1 vectors together.
Maximum128 existing yaw-objective calls per individual successful solve. Total
four variant combinations across 11,635 observations <=46,540 PnP invocations;
<=300s per stream per executable. Rough original-run evidence suggests 4–6 minutes
for fixed replay plus build/analysis, not a success or hardware timing promise.
Record branch/construct/solve timing and all failures. Source/inputs/analysis gates
must be sealed and reviewed before candidate output evaluation.
