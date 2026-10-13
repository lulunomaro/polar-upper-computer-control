# P4 tracker integration source API, before implementation

Owner of source/ and source_tests/: geometry/candidate author. Wrapper/scripts/tests_wrapper/
evidence/ owned by integration author. Old P4 and T2 stages stay immutable.

Behavior anchor: autoaim-adjacent-visibility-recovery-v1/baseline_source/module/tracker/model/robot.cpp,
its baseline.o and baseline_source headers/full_state_trace.inc. This is diagnosed T2;
NOT the neighboring source/ failed visibility candidate and NOT plain 079a.

## API

p4init::FrameId { uint64_t episode, sequence; int64_t exposure_ns; }.
FeatureKey includes exact K9/D5/odom camera quaternion4/translation3 IEEE doubles.
ObjectKey is frozen P4 Key: genre/color/shape/confidence and float32 corners/center.

widest_index(span<const Armor2d>) is extracted verbatim in behavior from RobotModel
init: best_width=0, abs(TR.x-TL.x), replace only when !(w<=best_width), original order.
Both preflight and the actual init use this same helper. No best-3D or GT mapping.

prepare(FrameId, CameraFeature, ordered full frame2D, changed flags, Policy) returns
PreparedCache { ready, reason, frame, feature, per-genre entries, solve count/timing }.
Policy::Legacy forces all ranking flags false. Policy::P4 uses exact supplied flags.
Only non-outpost genres are prepared, matching kernel's RobotModel loop; each entry
retains the complete ordered genre span, global source indices, widest local/global
index and default-call flags (both false). One standalone RobustPnP executes at most
once per genre per prepare, under a new one-object P4 scope and its own default flags.
No-widest and ordinary PnP false are cached original failure results, not exceptions.
A thrown original operation makes preflight unavailable; wrappers never submit it as
a successful original fallback. A candidate exception can select a separately valid
original frame/cache before tracker mutation. The source builder never touches tracker.

Each call result contains bool and optional full RobustPnP::Result. Failed calls do
not invent pose values. Positive geometry is not tightened for cached legacy calls;
original bool/failure semantics must remain exact. Final P4 PoseEstimator domain gate
remains separately enforced by the wrapper. Candidate duplicate/ambiguous object-key
provenance rejects the proposed cache; original deterministic ordinal legacy may still
be used without guessing an enabled flag. No unresolved proposed provenance commits.

RuntimeGuard(const PreparedCache&, expected FrameId) exposes one immutable current-
frame cache and a separately mutable diagnostic usage/fault state. Repeated speculative
same-frame init reads are allowed and never consume a one-shot token. No cache creation
or PnP optimization happens during lookup. RAII restores prior pointers on all exits.
Nested guard or mismatched expected frame is sticky fatal. Clear state only by creating
a new external runtime guard, never midway through one tracker.execute.

lookup(span, feature, default_flags) returns {active, fatal, optional entry pointer}.
When inactive, original direct code is untouched. When active, compare exact full span,
feature, flags and selected index to prepared entry before ANY init state mutation.
Empty/unregistered/mismatched calls set sticky fault and return fatal without throwing.
The RobotModel hook returns false on fatal; wrapper must check guard.fatal() after
tracker.execute and BEFORE fire_control/normal stdout, emit a separate error and stop.
That late failure is NOT a rollback and must not replay the original on mutated state.

On a valid cached call, original init still performs its own original mutations,
widest selection and all center/yaw/count/covariance logic; only the pure bool/result
of the identical selected PnP is read from the immutable cache. No H1 change.
Ordinary cached false follows the exact old return path. No cache is used for outpost
(which uses full PoseEstimator 3D), rune/icon solve paths, or absent-context fixtures.

## Qualification and build

Before behavior runs: tests for width ties, default-vs-PoseEstimator flags, full feature
bit identity, center/corner metadata, stale frame/sequence/episode, repeated lookup,
missing/extra/reordered/duplicate provenance, false result, std/nonstd exception and
RAII, inactive legacy, mutation-before-fault protection. Source-backed synthetic PnP
preflight/direct bool+full result parity under original and P4 scopes; no NN/renderer.

Changed TUs: P4 RobustPnP, this init-cache helper, T2 diagnosed RobotModel hook. Original
non-PnP/non-model objects remain reused. No full clean-build claim. Init prep budget is
one original and one proposed solve per observed non-outpost genre, <=2N per image,
never per held100Hz control. Wrapper records actual calls/cost and single tracker commit.
Only R0/RI preparation and exact isolation are currently authorized; RC waits review.
