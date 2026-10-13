# P4 complete-tracker integration: baseline and isolation checkpoint

Status: author CPU/R0/RI qualification completed; independent final result review
pending. RC candidate control, neural detection and new GL/image episodes have not
run. This is not an aiming-performance improvement claim or a hardware qualification.

## Results

- Eleven streams, R0 and RI each27511 controls with all21 original fields.
- Seven original T2 references:17507 control outputs and every original model JSON/
  full Robot covariance are byte-identical. Four05/06 streams are explicitly new
  T2 baselines, not previous40f7/079a results.
- RI genuinely executes P1/P4 current-frame pixel/PnP preparation and both call-
  specific init tables, then selects the complete original frame. All original
  state and new deterministic init/kernel/wrapper events equal R0 exactly.
- Each route accepts9900 positive exposures. The denominator is9911 scheduled
  images including eleven time-zero inputs rejected by the original timestamp gate.
- Independent reviewer counted89 actual init cache hits across9900 RI frames and
  zero ready-false direct fallbacks. No fake cached qualification from empty traces.
- Actual integrated RobotModel/cache proxy: unchanged90 lifecycle assertions and
  17 recorded assertions pass. Original18-motion diagnostic remains1406 accuracy
  assertion failures and2 readiness-false samples, identical direct/cache; those
  known failures are not called successful accuracy tests.
- Fixed missing-frame exposure25→300ms exercises kernel external reinitialization.
  R0/RI all21 output/state/covariance match, with2 real cache hits.
- Late identity-fault test: first three controls valid, fourth request yields only
  error and exit2; no fourth normal21-field output or fire processing is published.
- Successful zero-accepted internal reinitialization is covered by original fixtures.
- The fixed pi camera/board transform fails the intended no-anchor coverage gate.
  It instead triggers zero-accepted recovery. Failure and original contract remain.
- A separately approved, mathematically constructed camera-at-estimated-center
  fixture confirms four predicted plate angles165deg. One no-anchor recovery is
  logged at both trial and commit (two records, one reinitialization). DIRECT/CACHE
  model JSON is exact; recovered/fresh state/P/Q/R/observable, count0, consistency
  and timestamps match. This is an artificial discontinuous coordinate fixture,
  not a physically continuous tracking trajectory.

## Implementation boundary

Original PoseEstimator runs at the current exposure from current original2D and
pixels. Saved3D is a parity oracle only; fallback never substitutes recorded3D.
The original init solve flags differ from PoseEstimator's configuration, so every
non-outpost object is separately precomputed at default init flags. Actual filtered
span/widest selection, repeated speculative reinitialization, camera/frame/key
identity and whole-result semantics are checked by immutable lookup. A late fault
stops before result/fire/control publication, never retries on mutated state.

RobotModel private state/P and lifecycle are exposed. Outpost/rune source and call
paths remain unchanged; their null/public-state checks here do not qualify active
nonRobot private covariances. No original source algorithm, Q, threshold or fire
policy was changed. No H1/Q/failed neighbor rule was folded in.

## Evidence and reproduction

PRERUN_SEAL.json fixes10273 inputs/dependencies/source/output identities. Use the
exact private workspace originals identified by that seal; this directory alone
is not a standalone clone with every model, PNG and dependency.

scripts/run_cpu_qualification.py and scripts/run_isolation.py refuse optimized
Python, mismatched seals and missing independent gates. Their fixed output paths
must not exist. Current records are immutable; rerunning requires a new reviewed
output stage, never deleting or overwriting these results. Every stream is bounded
by300wall seconds and checks at least1GiB free storage before launch.

Original build001 missing-include, build002 formatting warning, and center001
formatting failure are preserved. The source owner supplied a token-identical new
cache TU; old seals remain. Six production/test-wrapper successful TUs, three proxy
TUs and two additional successful boundary-fixture TUs were used. Extra boundary
compile failure was formatting-only before any fixture executed. Unchanged objects
were reused by exact command/source/header identity, not silently rebuilt.

See evidence/ISOLATION_RESULT.json, evidence/cpu-qualified-001/RESULT.json,
extra-no-anchor-001/RESULT.json (coverage failure), and
extra-no-anchor-center-002/{RESULT.json,COUNT_REVIEW.json}. Source qualification and
its exact-format revision are separately frozen by the source owner. The proposed
RC double-transaction rule is only a design in proposals/RC_INIT_TRANSACTION.md.

Git publication is still blocked. All private material remains local.
