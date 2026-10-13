# Source qualification clarifications, before integrated behavior

API_PLAN.md remains the initial, superseded per-genre proposal. API_PLAN_REV02.md
is the operative per-object cache design; this note fixes the following reporting
and edge-case details without changing the approved candidate selection algorithm.

- The diagnosed T2 anchor contains robot.cpp plus association_transaction.hpp and
  causal_audit_state.hpp. Its full-state trace is embedded in robot.cpp; there is no
  full_state_trace.inc dependency. ROBOT_SOURCE_ANCHOR.json binds the real source.
- Empty actual init spans and spans with no positive original width are ordinary
  unsuccessful init paths. With a valid current-frame guard/feature they report
  no_widest and do not set fatal. Unknown keys, repeated or reordered identities,
  mixed genre, changed feature/flags and stale frame identities remain sticky fatal.
- Cache readiness certifies provenance and completed source calls, not successful
  or physically accurate PnP. Ordinary solve=false is cached without fabricated
  result. We do not tighten legacy geometric acceptance. The separate full-frame
  P4 PoseEstimator transaction enforces its existing domain/coverage gate.
- prepare bounds original+proposed source calls by 2*N non-outpost observations per
  new exposure; no preparation on held control ticks. Lookup is allocation-free;
  building the tables and guard usage counters may allocate before tracker mutation.
- The raw/no-scope original source diagnostic reason scope_invalid_legacy maps only
  to explicit-false-scope unchanged_legacy for the paired mechanical probe. Source
  bool, full Armor3d IEEE values, all branch counts/indices/flags/cost bits and other
  reasons remain exact. That reason difference has no control role.

## Completed source mechanics (not tracker qualification)

76 synthetic-stub assertions passed ASan/UBSan with detect_leaks=0. They cover
source false, std/nonstd exceptions, RAII, empty/no-width spans, filtered subsets,
width ties, full key and all 21 camera fields, signed zero, flags, stale identities,
nested guards, malformed mask/duplicates, immutable repeats, and sticky late faults.
These false/exception paths are stub tests, not real PnP rejection coverage.

The fixed first 16 nonempty archived frames from every one of the 11 streams produce
176 frames, 474 paired default-config source calls (948 actual native source solves
including preparation), and 5980 assertions. All 474 calls on each side succeed;
all full results and numeric branch records agree by IEEE bits. Original direct
calls have no scope; proposed calls have independent one-object scopes. Parsing
center uses exactly .25f*(tl+tr+br+bl), matching the original parser. Grouped lookups
check the exact actual filtered-span widest key, with repeated immutable reads.
No image was loaded and no GT was read by this probe.

Initial compile failure (ambiguous id name), initial successful scope-limited probe,
and the expected unscoped diagnostic-reason mismatch are retained separately.

Integrated R0/RI, actual successful init/full covariance, >.25s reinit, both internal
reinit paths, recorded safety fixtures, full detector-object identity, late-fatal
suppression before fire/stdout, and whole tracker/kernel state parity remain pending
with the integration owner. RC, NN and new rendering are not authorized by this
source-only qualification. No hardware/runtime latency claim.
