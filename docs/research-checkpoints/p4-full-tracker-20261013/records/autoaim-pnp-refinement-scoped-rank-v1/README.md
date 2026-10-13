# P4: P1-change-scoped constrained ranking

**Author result: PASS the pre-registered offline PnP gates on all 11 fixed streams.** This is a limited old-corpus result. P4 was designed after P3 failed; the 05/06 streams are not an unseen holdout for P4. Tracker, image-actor, independent new-seed and closed-loop qualification remain open.

## What changed and why

P3 applied its new final-constrained-cost branch ranking globally, including unchanged observations. P4 enables that ranking only for an observation whose frozen P1 transaction actually changed its float32 corners. The enable condition uses no GT, pitch sign, scene label, future data or fitted cost threshold. Other observations execute the full original legacy winner path. The original PnP filter/constraint optimizer and P3 ranking logic are otherwise unchanged.

The per-frame ordered context validates complete metadata, all corner bits and derived center bits before the first original source early return. Equal objects are consumed by position. Missing, excess, reordered or mismatched context disables ranking and fails the frame transaction. RAII restores mask/log context on ordinary and nonstandard exceptions. Source absent-context behavior is legacy. This research wrapper provides the mask; current production callers do not automatically provide it.

A fresh full PoseEstimator handles every proposed vector/image, including the original outpost distance/adjacency logic. Any unchanged observation whose raw accepted/rejected membership or full 3D object differs from the original makes the whole frame return exact original 2D+3D. Individual inconsistent outputs are never spliced. No-change frames return the full original output. All raw trial outputs and mismatch lists remain, so outer rollback cannot hide isolation failure.

## Mechanism and bit-exact prerequisite

28 selector, 30 transaction, 43 scope/unchanged-boundary and 5 geometric metric checks passed. ASan/UBSan enabled for C++ helpers with leak detection disabled for the documented container LSan limitation. Initial source preparation referenced an external header as if copied locally; initial compile then exposed a hook inserted into the helper instead of solve; a separate rev02 build stopped on an inherited seal path typo before compilation. All failures/scripts/source snapshots/logs are retained. The successful build is BUILD_MANIFEST_REV03.json; no behavioral replay occurred before corrections, tests and independent source seal.

The unique forced-legacy pass reproduced all 9,911 full-frame P2 raw outputs typed/IEEE exactly before outer transactions. All 5,447 enabled same-input trial scores/proposals match frozen P3; all 6,188 disabled observation outputs match original accepted/rejected identity and values. Candidate mode reproduces forced enabled scores and every single-branch original output. There are no context errors, extra-trial exceptions, or raw unchanged-object mismatches in this corpus. Synthetic negative tests cover their fail-closed behavior.

## Full 11-stream PnP results

Center RMS units are meters; normal RMS/max units are radians. All original accepted targets and their original diagnostic board mapping are retained.

| Stream | Center RMS original / P4 | Normal RMS original / P4 | Normal max original / P4 |
|---|---|---|---|
| development03 | 0.417527 / 0.249614 | 0.285372 / 0.221044 | 1.844603 / 1.511106 |
| dynamic_stage1_01_constant_3.5m_s131071__old | 0.406551 / 0.276739 | 0.319412 / 0.249929 | 1.925603 / 1.032168 |
| dynamic_stage1_01_constant_3.5m_s131071__combined | 0.420683 / 0.255725 | 0.287049 / 0.220510 | 1.598175 / 0.980561 |
| dynamic_stage1_02_sine_nonreversing_3.5m_s131071__old | 0.408824 / 0.274935 | 0.323340 / 0.237026 | 1.887420 / 1.695387 |
| dynamic_stage1_02_sine_nonreversing_3.5m_s131071__combined | 0.421283 / 0.266822 | 0.293454 / 0.215895 | 1.608879 / 0.826471 |
| dynamic_stage1_04_alternating_plate_heights_3.5m_s131071__old | 0.429869 / 0.238832 | 0.266774 / 0.201371 | 0.875287 / 0.800960 |
| dynamic_stage1_04_alternating_plate_heights_3.5m_s131071__combined | 0.423786 / 0.253003 | 0.300596 / 0.233942 | 1.537647 / 0.733373 |
| dynamic_stage1_05_whole_target_vertical_sine_3.5m_s131071__old | 0.411308 / 0.273893 | 0.305934 / 0.222520 | 1.903013 / 1.009139 |
| dynamic_stage1_05_whole_target_vertical_sine_3.5m_s131071__combined | 0.419747 / 0.257980 | 0.271930 / 0.223620 | 0.818849 / 0.818849 |
| dynamic_stage1_06_combined_3.5m_s131071__old | 0.414176 / 0.263787 | 0.304564 / 0.214158 | 1.827040 / 1.255456 |
| dynamic_stage1_06_combined_3.5m_s131071__combined | 0.425620 / 0.258798 | 0.262534 / 0.199838 | 1.965304 / 1.621630 |

Every stream improves center and normal RMS. Maximum normal error improves in 10 streams and is exactly unchanged in 05-combined. All original per-stream center RMS/normal RMS/normal max non-regression gates use the previously frozen 1e-9 roundoff allowance. No gate was loosened. Existing window/view/refinement/commit RMS strata contain no newly adverse aggregate. Full P2/P3 paired metrics, p95/max and signed errors remain in COMPACT_RESULT and PNP_EVALUATION_RESULT.

These aggregate successes do not mean every estimate improves. Among 9,289 accepted target pairs, center error improves for 5,384, worsens for 15, and is equal for 3,890. Normal error improves for 5,356, worsens for 43, and is equal for 3,890. The worst retained normal error is **1.695386652rad (about 97.1 degrees)**; observations beyond 90 degrees reduce 17→3, not zero. Original center RMS ~0.407–0.430m becomes ~0.239–0.277m, still a substantial absolute error. OBSERVATION_TRADEOFFS preserves all per-stream counts and largest increases; it is descriptive post-result reporting, not another gate.

Coverage: 9,911 frames, 11,635 total2D, 11,625 accepted3D unchanged, 9,293 target2D/9,289 original accepted targets; original4 rejected targets remain explicit. No new acceptance or lost original acceptance. 4,425 frames commit P1/P4; 5,486 frames take exact no-change original output. 5,399 refined targets commit. Across all classes, 174 calls change branch. All 6,188 unchanged observations remain original; no coupling fallback was needed. Other-class outputs are retained without inventing target GT metrics.

## Timing and reproduction

One worker; OpenCV/OMP/BLAS threads=1. Native C++ PnP and archived PNG decode ran, not NN, full autoaim actor or simulation. Each mode/stream had a 300-second hard limit. Construction median across streams 10.6–13.7us, maximum2.06ms; full-vector solve median214.5–273.5us, maximum2.85ms. Total per-frame parse/decode/construct/solve/serialization median11.45–11.81ms, worst79.52ms on shared cloud CPU. These are offline observations, not hardware real-time guarantees. Unlike P3, each P4 frame contains one proposed-vector solve, so total timings are not directly the same workload as P3 two-vector total. No per-branch timing was added.

PRE_EVALUATION_SEAL.json binds 10,845 source/input/dependency identities, SHA ab6dcc07ad298e05a37a376468b4db346e1ce675bb7cd557aee7e568b5ec7335. The optimizer block is byte-identical to P3; the inherited original-copy proof still applies. Actual link commands/objects are in BUILD_MANIFEST_REV03 and LINKED_OBJECTS_CLARIFICATION. Original non-PnP objects and original external PnP header are reused; this is not a clean full-source build.

To reproduce, use a separate WORKROOT with exact frozen P1/P2/P3/source/scene/runtime/input archives as named in the manifests. Do not rerun into this frozen directory: output creation is exclusive. Build the corrected rev03 entry, run mechanics/geometry, then run_stage.py isolation; inspect the full raw IEEE gate before candidate. The candidate and evaluate.py use the identical sealed full11 input corpus. Minimal text publication excludes PNGs, objects, binaries, weights and large raw rows; clone alone is insufficient. Logical path labels in a publication need explicit migration and renewed identities, not blind script execution.

## Scope limits and required next integration proof

The archived original3D is the complete offline fallback. A live integration must actually run the original full persistent PoseEstimator on the current original2D and snapshot its result/state before a P1/P4 trial; an archive cannot supply a new-frame fallback. The current tracker also recomputes RobustPnP internally during widest-board initialization/reinitialization. That call is outside this PoseEstimator mask and would default to legacy. A complete P4 tracker experiment must either explicitly declare this mixed behavior or carry the exact current-frame P1 identity into a separate verified init call context. Simply injecting P4 3D is not full online integration. No such integration was executed in this stage.

Evaluation uses the original fixed core-based matching, with its selection bias. Per stream 301 exposure alignments use actual recorded ticks; 600 use separately source-validated prescribed exposure-time reconstruction, not individually recorded exposure GT. Camera pose is archived, never fitted. The fixed simulated geometry and lighting do not validate physical camera calibration, real 20cm images, arbitrary pitch/roll or exposure behavior. All 11 streams were previously examined; independent new-input validation remains required.

This stage supports preparing a separately reviewed tracker integration, not production replacement or a match-hit-rate claim. P2 and P3 remain failed, frozen and included in the comparison history.
