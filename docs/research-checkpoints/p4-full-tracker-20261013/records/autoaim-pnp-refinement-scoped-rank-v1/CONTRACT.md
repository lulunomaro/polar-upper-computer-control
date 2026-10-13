# P4: constrain ranking changes to P1-changed observations

## Hypothesis, scope and prior negative evidence

P3 is rejected by its pre-registered maximum-angle gate. The full-population read-only
diagnostic finds 124 P1+rank switches worsen the same-input legacy normal, including
114 observations whose P1 refinement failed and whose original corners are unchanged.
P3 deliberately extended the new ranking to those observations. P4 tests the narrower
engineering boundary: change branch ranking only when the upstream P1 transaction
has actually changed that observation's corners. This is a new policy registered
after P3 results, not a hidden repair of the old gate and not a fresh holdout study.

No GT, target physical identity, pitch sign, source scenario, raw/final cost margin,
reference error or future data enters the enable condition. All inherited P1 rules,
original PnP filters, optimizer, calibration and P3 final-cost rank/tie rules stay fixed.
The same 11 streams and original per-stream center RMS, normal RMS, normal max and
coverage gates apply, with the previous 1e-9 roundoff allowance. Both failed P2/P3
comparisons remain visible, with all original targets/rejections/classes/time strata.
No tracker, detector network or renderer is run.

## Actual input/transaction boundary

The P1 mask is derived only from exact original-vs-proposed float32 corners and
same observation metadata. A true flag requires P1's committed changed-corners
result; no-change/failed-P1 means false, even if the other armor in the frame changed.
No frame-wide enable that accidentally changes unrefined neighbors is allowed.

Use a scoped per-frame context in the small native research wrapper, containing
ordered expected proposed 2D objects and their exact change flags. Each source
RobustPnpSolution call verifies/consumes its actual 2D object against this context.
Absent, invalid, reordered, duplicated or exhausted context does not enable ranking;
any context mismatch is also a whole-frame transaction failure. Context is cleared
by RAII on success/exception; no state persists into the next frame. This is an
explicit input to the research integration, not a claim that the current production
caller already supplies P1 refinement metadata.

The original raw IPPE winner and its original constrained optimizer always run first.
For flag=false, return that complete legacy result directly without optimizing an
extra branch. For flag=true, use precisely P3's <=2-branch ranking and additional-
trial exception/NaN/geometry fallback. The forced-legacy build runs the same enabled
trials but returns legacy. Legacy exceptions/rejection remain legacy. No score gate,
new tolerance or new filter is introduced.

A full fresh PoseEstimator processes the full proposed vector and image per frame,
including unchanged outpost distance/adjacency optimization. The existing member
state is isolated to this frame, as in P2/P3. The old/persistent vs fresh-original
full corpus parity remains a prerequisite. Single-object shortcuts are forbidden.

Before committing, require all original accepted observations retained, every
changed observation accepted, unchanged labels/unique input IDs, finite/unit pose
and positive camera-forward depth. Additionally every unrefined observation's full
accepted/rejected membership and full 3D object must exactly equal the archived
original. If any unchanged object differs due to full-frame/outpost coupling or
numerical/state effects, reject the ENTIRE trial and return exact original 2D+3D;
do not splice inconsistent individual objects into one frame. Log the mismatch and
all raw outputs. For a completely unchanged frame, return complete archived original
2D+3D; forced-path raw reproduction is still checked before this outer bypass.

This therefore proves a stronger operational boundary than simply discarding visible
commands: any unrefined output is original bit-for-bit, including in mixed frames.
The observed coupling-fallback rate and lost refinement opportunities are explicit;
zero observed fallback is not a general proof of statelessness.

## Mechanical and exact-output gates before performance

1. Scoped mask tests: absent/false/true context, wrong order/metadata/corner, duplicate,
   missing/excess calls, exception cleanup, mixed frames and no GT fields.
2. Retain original P3 28 selector checks and P2 30 transaction cases; add unchanged-
   object/member preservation, changed-neighbor plus unchanged outpost, mismatches,
   and complete rollback tests. Simulated fixtures are explicitly synthetic.
3. Compile forced-legacy/candidate from identical sources except forced return macro.
   First run forced-legacy over all 11 streams. All raw full-vector proposed outputs
   must typed+IEEE match P2 raw outputs before any outer merge, including non-target
   and outpost. Every flag=false call must use legacy; single-branch complete objects
   match legacy. Original rejection and output order are retained.
4. Reviewer signs this gate before the unique candidate run. Candidate same-enabled-
   trial scores/order/proposal must equal forced mode; every false-mask raw object
   must exactly equal original, or full-frame fallback is exercised and recorded.

## Evaluation, comparison and budget

Score all 9,289 originally accepted targets plus explicit 4 original target rejections;
retain 11,635 all-class 2D and 11,625 accepted 3D coverage. Do not rematch GT or silently
remove ambiguous/invalid cases. Report all original RMS/p95/max/signed errors and
existing time/view/P1/fallback strata; gate all 11 streams on center RMS, normal RMS,
normal max non-regression and unchanged original acceptance. At least one improvement
is required. Report P2 and P3 P1+rank paired errors, new acceptance, changed branch
and refinement commit rates, no-change output equivalence, and every adverse stratum.
GT is read only by the offline evaluator after raw replay.

One worker, OpenCV/OMP/BLAS threads=1, no new NN/GL. At most two new PnP translation
units plus two small wrappers, reused frozen non-PnP objects. Two replay modes ×
11,635 observations <=23,270 RobustPnP calls, each <=128 inherited yaw evaluations;
only changed observations can evaluate the extra branch. Each stream/mode has the
same 300-second hard cap. Expected decode-dominated replay about 4–5 minutes including
both modes, plus compilation/evaluation; not a success or real-time guarantee.
Record construction/full solve/shared frame elapsed distributions; no need to add
extra per-object optimizer calls for timing. Seal all sources/inputs/evaluation
before results. Failures remain separate immutable checkpoints. A passing PnP-only
gate requires new authorization/qualification before tracker or closed-loop use.
