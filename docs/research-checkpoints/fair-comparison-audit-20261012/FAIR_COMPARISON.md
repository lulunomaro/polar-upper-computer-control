# Fixed-observation fairness audit and minimum executable plan

2026-10-12, independent review. This stage reads and hashes saved evidence only.
No renderer, actor, detector, remote compute, hardware or new build was started.
The inventory script and INVENTORY.json contain exact paths and identities.

## Finding

A genuine fixed-commit NJUST source and runnable historical headless binary exist.
They are not the local `40f7` baseline, production `079a`, or research T2. No
qualified original-NJUST numeric-injection actor was located. Consequently the
current H1 versus T2 seven-stream test can qualify a local mechanism/regression,
but cannot by itself establish an improvement over original NJUST or an increase
in closed-loop hits.

The original source archive has 204 files, all SHA256 and listed Git blob hashes
match. The 079a archive has 262 files, all listed SHA256 hashes match. Both original
headless binaries, YAML/executor files and shared model match their original specs.
This is identity verification of saved artifacts, not a new run or a proof that
those binaries match a currently running NUC process.

## Three distinguishable baselines

| Baseline | Identity and scope | Key execution qualification |
|---|---|---|
| Original NJUST | Alliance-Algorithm/rmcs_auto_aim_v2, `4f4340956a989b0d3ecd4fbd94b1e72a301293cd` | Historical synchronous headless binary `2fe33ca84c680a506949312f51a72b2a1ca5be01150455b0ec063426a96774c7`; clean 29-TU build, fixed source and original policies, ROS IO/clock replaced by JSONL shim. |
| Production-source 079a benchmark | `079a7fe29966fe467630f0c4ab8c3ed075edaad9` | Historical binary `a35355c8c1f6daccdc55297656e3289520a7adbe3584ddf40145f61ca951a8be`; benchmark explicitly requires `multi_ekf\n`, not production small-gimbal default single. |
| Local T2 research | RobotModel source `4e7ac62e766f2f6b045f7cc94be8bc4c590ca1475d64519d2533a462dc1ef75e`, transaction helper, all other 079a components | Formal trace-off binary `e69fbb9eb39bb421458ada703656d7d83446fe0f749fa5bdf28ac612d397e795`; one RobotModel TU rebuild/relink. Numeric actors have separate wrapper and trace identities. |

The historical headless BUILD_QUALIFICATION timestamp is
2026-10-12T01:48:34.856865+00:00. Its fixed protocol is
portable-rmcs-distance-dr-timing-v4-code-diagnostic-v1, runner rmcs-sync-rebuild-v2.
It qualifies the historical image wrapper; it does not automatically qualify a
new numeric wrapper. `upstream_robot_translation.cpp` includes the verified
unmodified original robot TU and supplies an abort-only missing default-constructor
symbol. A run that reaches that trap is invalid; no replacement model/config is
silently supplied.

The separate covariance `.eval()` correction and failed continuous-Q/neighbor
candidates must not be silently blended into a T2 baseline. Likewise a
T2-RobotModel/T3B-fire combination is not the complete T2 actor. The saved Q-study
T2 numeric link explicitly uses original trajectory plus the T2 diagnostic fire
object; the T3B link uses distinct fire/trajectory objects.

## Common fixture and real differences to retain

Both historical image actors use the same 1440x1080 frames, 640 detector input,
CPU detector, original exposure pose/own state/control clock, common model
`shenzhen-0526.onnx` (4,359,932 bytes, SHA256
b53470b42a5778aca8f3382ebe3c623482599cbf8ebad2e9a0dcc0c7f42c9255), and inherited
K/D. K=(fx1722.231837421459, fy1724.876404292754, cx701.3056440882832,
cy564.5821718351237); D=(-.064232403853946,-.087667493884102,0,0,.792381808294582).
This is an explicit same-calibration simulation assumption, not fresh calibration
of the recent physical small-gimbal camera.

CONFIG_DIFF.patch lists the complete fixture YAML delta:
- Original NJUST theta/omega process-noise diagonals are 1e-3 and 1.0; 079a/T2 use
  1e-4 and .2. These are algorithm configurations, not equivalent covariances.
- Image margin is 50 versus 10 pixels. Original source derives image limits from
  2cx/2cy; 079a has actual image dimensions and accepted observation guards.
- Visualization frame rate is 60 versus 30, but native visualization is disabled.
- Detector confidence/score/NMS .5/.7/.3 and CPU/640/ROI-off are shared.
- Candidate executor supports and configures muzzle offset (.38,0,0)m; original
  NJUST has no corresponding algorithm field. Identical physical fixture does
  not imply identical ballistic origin compensation. Do not backport it into an
  actor called original NJUST.
- Source-level policies also differ: distortion-aware observation Jacobian,
  reinit covariance/count reset, symmetric angular-speed and other state clamps,
  300px innovation rejection, reinitialization/fallback rules, observation
  ordering and expiry handling. Original headless wrapper retains original
  100ms target expiry and unsolved-result behavior; candidate retains its guards.
  T2 adds transactional association only on the 079a path.

Original-default comparison should retain each algorithm's frozen defaults and
report these differences. A matched-Q/margin/muzzle ablation is a separately named
hybrid, never evidence about untouched upstream. No such ablation is proposed now.

## Available fixed-observation data

INPUTS.json supplies seven already-seen streams: one T3B reversing case03 and old
40f7/079a versions of constant01, nonreversing02 and height-alternating04. Each has
2501 requests and 900 saved measurements. The original case03 diagnostic captured
900 measurements from 901 source PNGs and passed all 2501 x 21 original fields;
that historical result must not be extended to an untested new actor.

The numeric wrapper injects both Armor2d and Armor3d, bypassing the outer detector
and pose-estimator call. RobotModel initialization still solves PnP from the
widest current Armor2d internally. Thus it is a controlled downstream test,
conditional on the recorded frontend, not a full perception comparison. The six
controls' `old` label means local 40f7, never original NJUST. They are previously
seen regression controls, not a statistically unseen holdout. Formal T2's own
six closed-loop trajectories have saved images/requests but no independently
qualified complete captured-measurement set for those exact trajectories.

## Minimum comparison plan, gates before claims

1. **H1 versus T2 (already authorized local candidate stage):** use unchanged
   seven streams, original T2 object/config and same numeric wrapper. First all
   seven preserve-original actors must match all 21 response fields, original
   causal events, complete committed state/P/cache/additions. Keep all exposure,
   reset and fixed forecast denominators. GT only enters the separate evaluator.
   Then run the pre-registered H1 candidate once per stream, preserve negatives.
2. **Add true NJUST conditional baseline:** compile only a new numeric main TU
   against the already frozen original-NJUST objects, without REBUILD_CANDIDATE.
   Freeze exact source, compiler/link inputs, original config and binary. Reject
   any unknown input field/clock change, nonzero inference count, constructor
   trap, NaN or output schema discrepancy. A numeric original-source actor has
   not yet passed its own equivalence gate; obtaining this is a prerequisite.
3. **Qualify the injection boundary:** a transport-only bypass-disabled path
   must match the old original-NJUST headless responses on saved requests.
   For equivalence of *injected observations* to that actor, use original
   NJUST-produced measured observations with retained identity; if none are
   saved, this needs one separately authorized CPU image pass on existing PNGs
   and an all-field gate. Reusing 079a/T3B measurements for a conditional test is
   acceptable only with that limitation stated; it cannot claim original
   perception equivalence. No new scene rendering is required for this step.
4. **Fixed numerical comparison:** original NJUST, 079a, T2, H1 receive the same
   frozen selected measured stream, same time/own pose/calibration, CPU and no GT.
   Keep original algorithm defaults distinct; use a single preregistered 3D
   geometry/continuity/coverage evaluator, fixed T2 forecast times, and report
   every output delta and missing result. Do not select streams or metrics after
   seeing results. Stage (2)-(3) qualification is needed before calling this an
   executed fair comparison; currently this is an executable plan with a gap.
5. **Full pipeline and closed-loop later:** image frontend and actual command
   feedback change observations. Open-loop replay cannot establish hit-rate or
   stability under changed feedback. After numerical gates, independently
   preregister same scenarios/seeds/start state/input sensors/rules/muzzle/clock
   and unmodified shot decisions for each actor. Existing six single-seed 3.5m
   cases do not cover the promised full distance/speed/dr matrix. No closed-loop
   run or renderer is authorized by this audit result.

The smallest useful immediate output is therefore the qualified T2/H1 mechanism
and regression result, with a truthful gap before a true NJUST performance claim.

## NUC and latest Git chronology

- `3574dff...`: archived export captured 2026-10-12T10:54:53.543223Z records
  416 model f4f630ec... and a multi_ekf file. This is an old snapshot.
- Later deployment records associated with 59e13/c1b989 declare 079a source,
  640/b534 model, GPU and initial40FPS/default single. c1b989's commit time is
  15:18:26Z. These records supersede the old snapshot as deployment evidence,
  but a document is not proof of the currently hot-loaded model/mode.
- New main e04bd32fbd036f8a7526d5d51f65dc621f1cb53c is a direct child of c1b989,
  committed 16:57:33Z. Its camera80 capture starts 15:45:22.221720Z for 20.0016s.
  Requested capture is 80FPS/2000us, GPU640 processing, hardware sync false and
  GPIO -1. The README's 40FPS section describes initial deployment; its later
  section explicitly records80FPS and preview30.
- The separate Git fetch/audit verified 22 text blobs and raw vision log; its
  independent regex recalculation matches all120 capture/processing/inference
  summary samples. Capture average80.0008FPS is a log aggregate, not exposure
  timestamps. Processing median75.35FPS and inference median10.705ms describe
  that archived capture, not current end-to-end control performance.
- Full camera extrinsic, optical exposure-to-motor delay/clock offset and
  stationary confirmation remain unavailable. Capture-time controller params,
  changed during the capture (564 active rows), differ from later saved values.
  Capturer parameter query is empty. Small-gimbal motor-gain edits and isolated
  endpoint rates must not be substituted into the frozen sentry trajectory.

These are provenance statements, not a live hardware inspection. No real motor,
serial, camera or NUC operation was performed by this audit.

## Reproduction

Run `python autoaim-fair-comparison-audit-20261012-rev02/verify_inventory.py --workspace /path/to/full/workspace --out /path/to/new/nonexistent/result-directory` using the
complete private evidence workspace. It verifies saved bytes and inventory only.
This summary does not bundle source/model/images/binaries; those originals and
referenced manifests are prerequisites. Do not interpret paths as a self-contained
public distribution. Reports contain no claim of current hardware or new accuracy.

## Revision02 verification-entry correction

Original historical freeze e1e87ec6 remains unchanged. That initial helper wrote
results in its own directory and returned success even when aggregate identity
checks were false. Revision02 requires an explicit new output directory, refuses
an existing destination before any output, and exits nonzero on identity failure.
The report conclusions and original saved evidence are unchanged. Two standard-
library synthetic negative tests cover these entry boundaries; they do not run
any model. Use only the revision02 command for verification.
