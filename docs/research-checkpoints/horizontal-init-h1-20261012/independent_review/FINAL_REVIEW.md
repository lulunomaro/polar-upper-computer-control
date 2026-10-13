# H1 bounded independent review

Decision: preserve as a failed promotion candidate. Source/mechanism and transport
isolation are verified; the registered no-per-stream-regression criterion fails.
No production, closed-loop, hardware, original-NJUST or hit-rate qualification.

## Verified findings

- Source diff has one computational change: horizontal normalization of the old
  initialization center direction, retaining original yaw/fallback/association
  and all noise/filter/fire parameters. No GT reaches source/helper.
-92 original build source/object/library/binary items and the rev02 focus amendment
  match. Actual widest-Armor2d source PnP returns the saved position/quaternion
  exactly. The first focus fixture's raw-enum mismatch is explicitly corrected
  by a separate sealed fixture; original artifacts remain.
- Independent quaternion/geometry/Brown projection reproduces the specific
  8.53s example. Four-model-board set's closest center error to the PnP center
  changes .06847895667m to numerical zero; corner-vector RMS changes
  37.59306973 to1.750825415px. This is internal geometric consistency, not proof
  of the actual physical vehicle center or recovery from the earlier association.
-6468 pre-run inputs were rehashed. Seven isolation streams have17,507 responses,
  each21 fields, all byte-identical to frozen T2. Excluding only new init_geometry
  records, every original JSON event including full state/P/cache/additions is
  byte-identical. No detector calls in any numeric run.
- Independent analytic motion/own-frame/state reconstruction verifies41,078
  exposure and common-future four-board-center metrics. Maximum difference from
  saved calculations is1.55e-15m. Fixed T2 times, all original denominators and
  missing-state coverage are retained; no GT-optimal single-board phase score.

## Primary registered result

Four-center forecast RMSE, metres:

| Fixed stream | T2 | H1 | Change |
|---|---:|---:|---:|
| development03 reversing | .3714851972 | .3713897008 | -.0000954964 |
| constant01 old | .2309562447 | .2299535393 | -.0010027053 |
| constant01 combined | .2033926867 | .1980961490 | -.0052965377 |
| nonreversing02 old | .2650918601 | .2644039414 | -.0006879187 |
| nonreversing02 combined | .2623949149 | .2620363896 | -.0003585253 |
| height04 old | .2243414539 | .2258142420 | +.0014727882 |
| height04 combined | .1998903731 | .1939298681 | -.0059605050 |

Six improve and one worsens beyond the registered1e-9m arithmetic tolerance.
The reversing-case reduction is only about.096mm; it is not a practical reversal
fix result. All seven retain comparison coverage and instance/reinit counts.
No post-result threshold adjustment, stream exclusion or firing change is justified.

## Safety/lifecycle evidence and limitations

Original90 lifecycle assertions pass. All18 motion diagnostics complete, but the
original1406 precision assertions still fail. readiness_false increases2 to4.
Do not turn process exit0 of this diagnostic into an accuracy PASS.

The original17-assertion recorded test fails at the requirement that the old
wrong-sign model must be reproduced (omega<-10 at.4125s). H1 is+12.21559018rad/s
there and does not satisfy that historical precondition. The original failure
and executable/source remain intact. An explicitly authorized separate supplement
changes only that one precondition into a log; the other16 original safety,
recovery, rejected-extra-bar, empty-observation and reinitialization assertions
pass for baseline, isolation and H1.

Two fixture model copies each have one internal reset. Baseline resets at.45s;
H1 at.17s. The reset timing moves earlier, without increasing the total count.
This is reported independently of the7-stream counts and is not itself evidence
of improvement. The later explicit1.10s reset is a test-commanded lifecycle check.

## Review scope and reproduction

The reviewer ran saved-file hash checks and independent numerical calculations,
not another actor, inference or renderer. Author helper logs report2293 ASan/UBSan
checks; this review verified their source/build/log identity without rerunning it.
Scripts in this directory require the original private workspace, author source,
all recorded runs and historical T2 baselines. They are not a self-contained
public benchmark. The GT calculation is confined to review_numeric_geometry.py.

Source/focus, isolation, fixture and numeric reviews have separate JSON results.
The preliminary seal remains history; this final stage does not rewrite its files.
Author final packaging/hash validation is a final identity check, not another
performance trial. Freeze negative results before any new proposal. The separate
true-NJUST numeric-wrapper qualification has its own prospective input and contract.
