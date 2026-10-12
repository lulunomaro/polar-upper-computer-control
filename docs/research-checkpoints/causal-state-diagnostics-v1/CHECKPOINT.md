# Default-off causal state diagnostics, bounded checkpoint

This is a private diagnostic research candidate. It adds observations of existing
RobotModel state; it does not implement either failed angular-forecast candidate,
change association choice, predict differently, change firing gates, or claim a
closed-loop accuracy improvement. Ground truth is never an actor input.

## Changes and identity

The two candidate implementation files are `source/module/tracker/model/robot.cpp`
and `source/module/tracker/causal_audit_state.hpp`. The adjacent
`association_transaction.hpp` is a byte-identical existing dependency, not a new
algorithm change. `DIAGNOSTIC_ONLY.patch` is the RobotModel delta against the
frozen T2 RobotModel SHA256
`4e7ac62e766f2f6b045f7cc94be8bc4c590ca1475d64519d2533a462dc1ef75e`.
Removing all 14 added `RMCS_CAUSAL_STATE_TRACE` blocks recovers those exact bytes.
The macro is not defined by default. Existing benchmark source, binaries and
results have not been replaced.

Enabled records describe new model identity, successful initialization/rebuild
basis, speculative candidate identity, prediction/correction before and after
omega/theta, associated model lightbar indices, candidate scores, and the final
whole-trial commit. Model lightbar indices are model-local assignments, not known
physical target identities. `control_ns` uses the existing adapter clock; it is
not claimed to be exposure time. Existing `tracker_frame`/`fire_horizon` records
provide measured exposure/output topology context. RobotModel reports four model
points; fire output records additionally expose the existing 1/4-point topology.

Clones retain identity; speculative successful initialization does not modify the
live model metadata unless that trial is chosen. Failed initialization does not
invent a successful new basis. A failed original correction can still be committed
by the original implementation before its caller discards it; this patch reports
that failure and does not alter or promise numerical rollback. Saturated counters
invalidate identity rather than recycle it. No general-purpose prediction cache
or production continuity guard was integrated.

## Actual tests and bounded results

- Metadata unit covers initial/reinitialization, discarded trial, chosen commit,
  failed-init identity, clone/recreation, counter overflow and scope-exit logging.
  `UNIT.log` is the original result; explicit checks also run with NDEBUG.
- Exactly two serial RobotModel TU compilations, macro off and on. All other actor
  objects were reused. First off link failed due to a mismatched trajectory object;
  the error is retained in `BUILD.log`/`off_link.log`. Recovery reused the already
  compiled off object and linked the matching existing T3B trajectory object.
  No third RobotModel compile occurred. The off compile's exact monotonic elapsed
  time was lost before the first link failure; its 20.424 s filesystem interval is
  only an estimate. On compilation took 17.601 s; final actor links 0.486/0.348 s.
  Full commands and input/object/binary hashes are in `BUILD_MANIFEST.json`.
- `PREFIX_RESULT.json`: the predeclared first 501 original case03 requests, 0–5 s,
  have byte-identical off/on stdout and typed-identical values for all 21 fields.
  There are 478 tracking responses and 49 shoot suggestions. Detector execution
  is false and inference_calls is zero in every response. Existing measured
  armor observations are injected through the explicitly diagnostic numeric API;
  original PNGs are decoded only for dimensions by the existing wrapper.
  This is not a new image-only benchmark result or an original-actor equivalence
  claim. Inputs and read-only images were hashed before replay.
- Prefix coverage: 2 instances, 123 successful correction commits, 39 multi-
  candidate commits, 4 nonzero selections. No actual rebuild or failed commit
  occurs in this prefix. Fire topology counts: 39 single-point, 439 four-point.
- `LIFECYCLE_RESULT.json`: only relinked existing numeric lifecycle fixture and
  geometry objects to the same off/on objects. Both variants passed 90 checks.
  Enabled trace has 4 failed/3 successful initializations, 76 commits including
  one failed correction and one `reinit_zero_accepted_corrections` rebuild.
  The `reinit_no_associated_complete_armor` branch remains unobserved in these
  actual-model runs. Metadata unit coverage does not replace branch qualification.
  Reused fixture/geometry have existing ASan/UBSan instrumentation, whereas the
  new RobotModel objects do not; this is not full sanitizer coverage.

Synchronous enabled stderr logging adds work and can block. Timings of these
numeric replays are not throughput comparisons or real-time qualification.
The 501-field equality claim applies only to this tested prefix. No renderer,
physics run, new detector inference, hardware control or paid service was used.

## Recheck and reproduction

Read-only verification, with no actor run:

    python verify_saved_evidence.py

Metadata unit (write to a new private directory):

    g++ -std=c++23 -DNDEBUG -Isource tests/audit_state_test.cpp -o /tmp/unique_audit_state_test
    /tmp/unique_audit_state_test

The build scripts are exact historical workspace recipes, not portable clean-
build entrypoints. `build_first_attempt.py` preserves the failed first attempt;
`build_retry.py` requires its successful off object. Use `BUILD_MANIFEST.json` to
reproduce corrected commands only in a new authorized workspace/output tree with
all recorded dependencies verified. Replay and lifecycle scripts require their
original signed numeric stream/config/objects at recorded private workspace paths.
They are not self-contained assets. Never rerun build scripts in this evidence
directory: some historical build writes can overwrite files. Replay uses exclusive
outputs and refuses existing files. Preserve original records before any rerun.

The source and text evidence manifest is `SOURCE_FREEZE.json`. Private object and
binary hashes are recorded as local artifacts but their bytes, third-party
libraries, original PNGs and models are excluded from the small evidence archive
and Git mapping. There is no claim of a clean checkout build from this archive.
Independent review lives in a separate directory so its verdict cannot mutate the
pre-review freeze. Prior failures and 10 per-shot counterexamples remain separately
frozen in `autoaim-independent-causal-review-v1`.
