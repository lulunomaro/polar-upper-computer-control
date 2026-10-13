# P3: constrained-objective IPPE ranking, complete negative checkpoint

**Decision: REJECT_PROMOTION for both rank-only and P1+rank.** Every stream improves center and normal RMS, with full original acceptance coverage, but pre-registered maximum normal-error non-regression fails. This is an offline PnP result, not tracking, closed-loop, real-image or original-NJUST-system qualification.

## Implementation and exact isolation

The original raw IPPE filtering and original constraint/yaw optimizer are preserved. The legacy raw winner is evaluated first; at most one other eligible branch is optimized under the same final sum-of-four-Euclidean-pixel-distances objective. Strict improvement chooses a branch; exact ties use original IPPE order. Any extra-trial invalid geometry/cost or exception retains the complete legacy winner. Legacy failure is not rescued. No GT or scenario label enters the native executable.

The forced-legacy executable computes both trials but returns the original winner. All 9,911 frames × two pixel variants reproduce archived original/P2 raw 3D objects bit-for-bit (typed JSON and IEEE doubles), before outer transaction handling. Candidate/forced trial scores and proposed winner also match exactly. All 3,418 single-eligible solves reproduce the corresponding original objects. Across both pixel variants there are 19,832 two-eligible solves and 20 source-rejected calls. No extra-trial exception occurred on this corpus; synthetic tests cover those fallbacks.

The whole-frame transaction retains exact original 2D+3D on failure. Unlike P2, unchanged corners do not bypass rank-only changes. Fresh full PoseEstimator instances are used for each frame and each variant; previous P2 original/fresh equality applies to this corpus, not general state equivalence. Full-vector outpost behavior is included.

## Fixed all-11-stream results

Metrics below use the original fixed diagnostic physical-board mapping. Center RMS is meters; normal RMS/max are radians. The mapping is not physical identity certification.

| Stream | Center RMS original / rank / P1+rank | Normal RMS original / rank / P1+rank | Normal max original / rank / P1+rank |
|---|---|---|---|
| development03 | 0.417527 / 0.417512 / 0.249596 | 0.285372 / 0.240016 / 0.187328 | 1.844603 / 0.889352 / 0.837178 |
| dynamic_stage1_01_constant_3.5m_s131071__old | 0.406551 / 0.406540 / 0.276727 | 0.319412 / 0.280237 / 0.234682 | 1.925603 / 0.751647 / 0.751647 |
| dynamic_stage1_01_constant_3.5m_s131071__combined | 0.420683 / 0.420677 / 0.255721 | 0.287049 / 0.268319 / 0.217186 | 1.598175 / 0.864049 / 0.864049 |
| dynamic_stage1_02_sine_nonreversing_3.5m_s131071__old | 0.408824 / 0.408811 / 0.274926 | 0.323340 / 0.268012 / 0.217489 | 1.887420 / 1.029537 / 1.029537 |
| dynamic_stage1_02_sine_nonreversing_3.5m_s131071__combined | 0.421283 / 0.421277 / 0.266819 | 0.293454 / 0.266743 / 0.211784 | 1.608879 / 0.908614 / 0.908614 |
| dynamic_stage1_04_alternating_plate_heights_3.5m_s131071__old | 0.429869 / 0.429859 / 0.238827 | 0.266774 / 0.252309 / 0.199400 | 0.875287 / 1.057177 / 0.872387 |
| dynamic_stage1_04_alternating_plate_heights_3.5m_s131071__combined | 0.423786 / 0.423777 / 0.252997 | 0.300596 / 0.282534 / 0.239853 | 1.537647 / 0.773041 / 0.773041 |
| dynamic_stage1_05_whole_target_vertical_sine_3.5m_s131071__old | 0.411308 / 0.411300 / 0.273886 | 0.305934 / 0.267318 / 0.223960 | 1.903013 / 1.115551 / 1.115551 |
| dynamic_stage1_05_whole_target_vertical_sine_3.5m_s131071__combined | 0.419747 / 0.419741 / 0.257973 | 0.271930 / 0.271545 / 0.228062 | 0.818849 / 1.035737 / 1.035737 |
| dynamic_stage1_06_combined_3.5m_s131071__old | 0.414176 / 0.414163 / 0.263778 | 0.304564 / 0.260189 / 0.212897 | 1.827040 / 1.339740 / 1.339740 |
| dynamic_stage1_06_combined_3.5m_s131071__combined | 0.425620 / 0.425611 / 0.258788 | 0.262534 / 0.248438 / 0.198531 | 1.965304 / 1.052361 / 1.052361 |

Rank-only fails max-angle gates in 04-old (0.875287 → 1.057177) and 05-combined (0.818849 → 1.035737). P1+rank fails the latter. No threshold was adjusted after these results. All unfavorable time/view/refinement/commit strata remain in COMPACT_RESULT and full reports: 21 for rank-only and 3 for P1+rank under the specified center/normal RMS stratum comparisons. These counts include overlapping strata, not independent events.

Both variants retain all 11,625 accepted observations and all 9,289 accepted target observations; no newly accepted or lost observation. The original 9,293 target2D includes 4 source-rejected target observations. Rank-only changes the selected branch in 683/11,625 accepted all-class calls; P1+rank changes it in 617. P1+rank commits 5,399 refined target corners. Other-label output changes are reported separately, not scored against unavailable target GT.

Each variant has 8,544 accepted nonempty frames and 1,367 exact empty-frame fallbacks. All frame/data coverage is retained. Original/P2 paired mean/RMS/p95/max are in COMPACT_RESULT; P2 remains failed and frozen.

## Tests, timing, reproduction and limits

28 selector checks, 30 whole-frame transaction checks and 5 evaluator geometry tests passed. ASan/UBSan were enabled for C++ helper tests with detect_leaks=0 because of the known container LSan limitation; no leak-sanitizer coverage is claimed. Independent source/isolation review precedes candidate execution.

PRE_EVALUATION_SEAL.json binds 10,594 source, input, dependency and original-output identities; its SHA is 75581f001f09ebf43aa5c4a256ae01b05e5ed69672a6f3c6e58eed0a210d051a. BUILD_MANIFEST commands are authoritative. LINKED_OBJECTS_CLARIFICATION lists the actual 15 objects per executable: inherited original_objects is only a baseline inventory; the old PnP object is excluded. This is minimal module recompilation/relinking, not a clean full build.

One worker, OpenCV/OMP/BLAS thread count 1. The native C++ replay performs PnP and image decoding; it does not run the detector network, complete autoaim actor or simulator. Each stream/executable has a 300-second hard limit; observed isolation streams take about 11–12 seconds. Solve/construct timings are in per-stream reports; total/decode belongs to the shared frame containing both variants and must not be added across reports. Per-branch timers were not instrumented; branch counts and aggregate full-vector solve timing are available. Timing includes shared-cloud scheduling and is not a hardware real-time guarantee.

Inputs include original 901 PNG exposures per stream (t0 explicitly empty), historical 900 detector invocations, and 2D/PnP/configuration archives. Evaluation contains 301 exact actual-tick exposure alignments and 600 source-prescribed analytic exposure-time reconstructions per stream; the latter are not individually recorded exposure GT. Reconstruction was previously validated against all actual 2,501 ticks per stream. Camera pose is always archived, not fit.

Reproduction requires the sibling frozen P1/P2 directories and original source/objects/dependency layout named in INPUTS/seals/build commands. Images, weights, binary runtime and private original archives are not supplied by a minimal source publication. Absolute source identities are historical; relocating them requires explicit path mapping and new identity checks. Do not run scripts over this frozen output directory: run_stage uses exclusive raw output creation to prevent overwrites. Use a separate reproduction directory, restore the documented dependencies, compile build.py, then run isolation first; inspect the bit-exact gate before candidate and the two evaluate.py modes. No performance claim may bypass the independent exact-output gate.

## Source limitation relevant to further research

A lower constrained reprojection cost is an image-fit criterion; it is not proof of a more accurate physical normal. The retained maximum-angle failures demonstrate this gap. Next investigation is read-only over all worsened observations, not fitting thresholds to the worst example.
