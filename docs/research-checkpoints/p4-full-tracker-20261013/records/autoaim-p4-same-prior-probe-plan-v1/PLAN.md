# Proposed single same-prior intervention; root approval required

Status: read-only inputs and original events prepared. No code compiled or actor run.
This is a diagnostic counterfactual, not an algorithm candidate or performance test.

## Fixed event and selection rule

The all11-stream chronology contains exactly one corrected exposure at which RC
uses unchanged original measurements yet accepts a different number of lightbars
than T2:06 combined, exposure13.8625s/control13.87s (4 versus3). This is the first
and only such structural event, with no tuned error-size threshold. The nearest
preceding actual refinement is exposure13.8375s/control13.84s. Original/refined2D,
original/proposed default-init tables, predictions/state/P and original runtime
records for these controls have been copied without value edits. Internal bar
labels are not ground-truth board labels.

The proposed intervention changes only this one preceding13.84s observation
selection and observes both its correction and the following13.87s correction.
It does not select GT-optimal associations, alter any state, R/Q, parameters,
thresholds, fire decisions or measurement values.

## Two arms and common prior

1. RC_identity: replay the exact frozen RC prefix with no override. Its entire21
   control fields and original/new deterministic state/P must match saved RC.
2. RC_single_original_observation: the identical prefix and algorithm, except at
   control13.84s choose the complete current original2D/original3D/original immutable
   default-init cache, instead of the eligible refined frame. Resume the unchanged
   registered route on subsequent controls and stop after13.87s.

Both are the RC trajectory up to the intervention, not fresh R0 priors. Thus the
control/state/P/cache/clock history through13.83s must be identical. The13.84s
predicted full Robot prior/state/P/camera and deterministic pre-correction metadata
must also match exactly. Association/correction differences from the two inputs
are outputs, not manually fixed or supplied identities. Both original and proposed
input branches must satisfy existing full-frame/table gates; otherwise record the
probe as unavailable and stop, without selecting another time.

Compare both arms at13.84s and13.87s: full state/P, actual chosen association and
accepted masks, consistency, delta omega, reset/fallback and output21 fields. Save
all candidate trials, not just winners. A changed result would establish a local
causal effect of that one intervention conditional on the shared RC history; it
would not show the source of the earlier divergent prior, a generally good repair,
closed-loop recovery, or hit improvement. An unchanged13.87s rejection would
falsify sufficiency of this immediate preceding refinement, not all past P1 effects.

## Minimal implementation / budget

Independent directory only. Reuse the exact frozen RC objects/config/executor/
model. Build one new main TU with a diagnostic-only compile macro and explicit
fixed intervention timestamp/arm. Add one clearly named diagnostic event for the
selection override; all other state/control fields retain their original meaning.
Do not modify P4/Robot/Tracker/PnP sources or the old artifacts. Original current
frame fallback is already atomically qualified; there is no manually injected P/Pose.

The frozen prefix has1388 controls and500 frame payloads (499 positive exposures).
Two processes therefore total2776 controls,998 positive image reads,zero detector
inferences andzero new rendered images. Each process has the existing bounded
process-group cleanup and <=90s wall limit. Estimated build20s plus numerical
execution20s, with separate source/hash/prefix and independent result review.
No third arm, frame extension, angle/threshold scan or automatic retry is proposed.

Before either arm runs, reviewer seals the main-only diff, full input/dependency
hashes, two commands, exact equality fields and diagnostic-event whitelist. The
identity arm must pass first. A new discrepancy aborts the intervention arm. The
saved traces lack per-lightbar K/innovation; this probe would retain actual
transaction prior/posterior and mask changes rather than inventing K attribution.

No approval to execute is implied by this plan or its inputs. No NN/GL/hardware or
new eight-episode holdout is requested here.
