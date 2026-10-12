# New observation-conditioned neighbor recovery, prospective contract

This is a NEW rule. It does not reclassify the failed70-degree posterior rule as
passed, and does not adopt the failed continuous-Q or single-frame IEKF proposal.
Base: original T2 mean/Q/H/R/fire plus the exact previously reviewed transaction
structure. No new GT, future input, detector inference, renderer or physical run.
No implementation/performance execution until independent contract review.

## Rationale and scope

The inherited70-degree gate enumerates predicted complete/partial hypotheses.
One actual archived detector-complete plate is70.411764 degrees by independent
XML/camera geometry. The source has no occlusion test; T2 already lets a CURRENT
complete observation try a predicted partial-front board. Therefore a new recovery
branch may check the observed complete quadrilateral and posterior front half-space
instead of imposing predicted-complete70 degrees again. No new fitted angular
threshold is introduced.90 degrees here is the zero dot-product front/back
half-space boundary, not a claim of perfect capsule visibility.

## Unchanged outer transaction

Execute original T2 and retain its whole precomputed winner. Extra candidates
only when original mature prior>=10 and prior consistency=true, original trial
regular/accepted/valid P and score, and precomputed T2 winner is regular but current
inconsistent. Trusted successful T2 never opens the new route. Original adjacent
indices a+/-1 only, prior neither bar visible, no opposite board, no duplicate,
max4 board trials. Each uses exact prior copy, existing8-coordinate matching,
sorted sequential EKF, original300px guard/clamps/consistency bound and Q/R.

Original partial trials and new trials share the unchanged full11D prior-P motion
cost and accepted-lightbar residual/R cost. Require same actually accepted observed
mask as original; unique strict Pareto dominator across the full pool. No new unique
winner means exact original T2 winner (which can be nonzero), complete state/P/
counts/camera/addition/epoch rollback. Commit once. No altered fire/readiness rules.
Dedicated isolation executes the work but commits the precomputed T2 winner.

## New extra-trial input and posterior validity

A. The selected observed Armor2d must actually contain four finite float32 points
in its original TL,TR,BR,BL correspondence. Never repair labels or reorder these
points. Require strictly convex positive winding in image x-right/y-down coordinates,
TL above BL, TR above BR, and left-bar midpoint to the left of right-bar midpoint.
All signs must be numerically resolved by the interval criterion below. Reject
self-crossings, reversed top/bottom, mirror left/right, duplicate or collapsed points.
This preserves the production detector's named upper/lower and left/right semantics;
it is a conservative recovery-only gate, not support for arbitrary inverted cameras.

B. Finite confidence strictly above the existing frozen detector's NMS
score_threshold, and <=1. Current qualified YAML supplies0.7, stored as detector
float. Proposed research helper uses the exact float0.7 representation with a source
hash/config identity gate. This is inherited detector acceptance, not a threshold
chosen from case03's0.70497 score. Source trace: armor_detection.cpp applies sigmoid to the raw score, first
filters min_confidence0.5, passes the same float scores to OpenCV NMSBoxes with
score_threshold0.7, and cast_to_armor_result copies raw.confidence into Armor2d.
The tracker filters color/genre/image bounds without recalibrating that score.
It is a network score, not calibrated probability of a correct/unoccluded board.
RobotModel currently does not receive detector
threshold context; this candidate is explicitly limited to this frozen pipeline.
No claim of generic deployable/configurable confidence policy. A subsequent production
port must propagate the validated threshold rather than silently retain this constant.
If independent review rejects this limited mapping, pause here before implementation;
do not substitute a new confidence threshold.

C. Extra correct_trial must be a regular accepted update, final P finite/positive,
same accepted mask, finite unchanged scores, final all-observation consistency=true.
Both observed lightbars belonging to this forced complete armor must be individually
found exactly once in TrialRecord by unchanged upper/lower pixel pairs, assigned
to forced-board ids2b/2b+1 respectively, and accepted. Other accepted bars cannot
stand in for a missing half. Duplicated/ambiguous correspondence makes it ineligible.

D. Inspect actual posterior, without manual phase rotation, center/radius exchange,
corner relabeling or state repair. Require board outward normal dot normalized
(board-center-to-camera vector)>0, all four predicted endpoints finite and camera
forward depth>=0.1m.0.1m is the existing projection_jacobian kMinDepth, not a new
range tuned from this frame. All projected corners must satisfy the same convexity,
ordering and nondegeneracy checks as A, preserving the named input correspondence.
The posterior may be in the inherited70–90 partial-front class. Neither a hard70
posterior gate nor a tuned77/83-degree gate exists in this NEW rule.

E. The front dot-product sign must be positive with a numerical rounding bound,
not merely positive because of a near-zero rounding artifact. Use the standard
three-product floating-point dot error bound gamma5=sum-error bound with
unit-roundoff epsilon_double/2: gamma5=5u/(1-5u), require
dot>gamma5*norm(n)*norm(v). Cauchy-Schwarz makes this a conservative bound
on gamma5*sum(abs(ni*vi)), avoiding a spuriously tiny tolerance for an edge-on
unit-vector dot. This guards arithmetic resolution, not all errors in estimated
pose or trig construction.
This is only arithmetic sign resolution, not pose-uncertainty confidence. No learned
or fixed angular margin. At a genuine ambiguous zero the new route abstains.

## Pixel numerical stability, not a fitted pixel width

All observed corners and production projections use cv::Point2f. For every scalar
p construct its one-representable-neighbor interval [nextafterf(p,-inf),
nextafterf(p,+inf)]. Perform interval add/subtract/multiply in double, expanding
every bound outward by nextafter(double,+/-inf). Test convexity determinants and
upper/lower and midpoint differences as intervals. A required positive sign must
have lower_bound>0. If an interval includes zero, reject as unresolved. This derives
the minimum distinguishable area/separation from the existing float32 storage,
without an empirical pixel-area/width threshold. It does NOT claim statistically
meaningful geometric certainty under detector noise; existing R and consistency
still apply. Finite/depth0.1 and original covariance numeric checks stay unchanged.

## Preregistered mechanism/negative tests, before replay

1. Independent projected planar armor, original K/D and .135x.056m landmarks,
center at optical(0,0,3.5)m. Outward normal initially(0,0,-1); rotate plane about
camera Y by each fixed incidence angle: 0,30,60,69,70,75,85,89,89.9,90,90.1,95,120,
179 degrees, and the mirrored negative yaw directions. This is a coverage grid,
not a threshold/parameter sweep. For0..89.9 allow valid full quadrilateral regardless
of70 category; for90 andback-facing>90 reject. Any genuinely float32 unresolved
near-edge projection must reject explicitly, not be forced to pass.
2. At each front-facing sample, LR swap, TB swap, both swaps, one diagonal swap,
collapsed bar, duplicate corner and NaN/Inf must reject. Negative/zero depth and
.1m depth boundary covered independently. No state-angle fix to rescue a mirror.
3. Occlusion/missing-data representations: one observed Lightbar2d and no Armor2d
cannot create extra complete candidate; a missing corner encoded as nonfinite or
collapsed quadrilateral rejects; partial accepted-mask and only one matched accepted
bar reject. If an occluded detector hallucinates an indistinguishable full finite
quad with high confidence, this DTO has no occlusion bit and cannot establish that
it is occluded. Save that indistinguishability limitation; do not fake a rejection
or claim all occlusions are solved.
4. Confidence values NaN,-1,0, nextafterf(threshold,-inf), threshold all reject;
nextafterf(threshold,+inf), .9,1 pass only the confidence subcheck; >1 rejects.
No confidence sweep or replacing numeric quality by GT. Synthetic all-.9 inputs.
5. Exact symmetry/cost tie, opposite board, duplicated candidate, unmatched observed
bar and false prior-consistency retain exact T2 including nonzero T2 winner.
6. Repeat original fixed micro seed and LR/TB, opposite physical label identical
pixel bytes,120-degree legal change; original helper33 and lifecycle90/recorded17.
7. All18 known synthetic motion cases6498 frames/6480 corrections. Preserve old
accuracy assertions. The4 T1 legal reversal cases must recover sign<=frame187,
frame185 error not worse, readiness181..216 not reduced; retain full179..195 rows.
Other14 trajectories' fixed rate/state/ready metrics all reported, not hidden.

## Identity and behavioral gates

Use exact original T2 baseline native objects/config; reuse its already qualified
complete-state logging TU, no rebuild if unchanged. Build only two new RobotModel
TUs(candidate/isolation), plus focused helper/geometry fixture TU. Freeze all sources,
inputs, objects, compiler/link flags before any result. No live configuration changes.

All7 frozen numeric streams, already seen regressions not held-out: development03
plus01/02/04 old+combined. Original T3B reference remains the previously frozen
response. First pass isolation must match original T2 all21 native fields including
identity and low bits, complete P/state/cache/Additions and corresponding causal
events; only extra speculative events and true candidate_count are predeclared
metadata differences. Independent old baseline complete-state trace must be available
for each stream, not synthesized from isolation. Unknown mismatch stops attribution.

Then mechanism2.34: actual new neighbor3 must satisfy new input/posterior criteria and
be a unique unchanged Pareto winner. No scripted model-id oracle inside the actor.
If not, reject this rule rather than soften any gate. If yes, run the fixed complete
7 candidate streams. Full03 omega RMSE must decrease with identical output timestamp
coverage/tracking and no extra reinitialization; every6 regression omega RMSE must
not increase beyond1e-9 arithmetic tolerance. Preserve all should_shoot changes and
all original shot times, full native differences and prior fixed-gauge evaluation
limitations. A failed condition rejects the candidate; no threshold retry.

No raw hit-rate or reduced firing denominator qualifies this stage. Physical phase
identity remains unavailable across full04 tracks, which still blocks any claim of
full closed-loop/real-hardware qualification even if these offline gates pass.
