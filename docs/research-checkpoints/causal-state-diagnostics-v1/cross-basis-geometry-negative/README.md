# Cross-basis physical-geometry evaluation

## Conclusion

The observation-conditioned candidate is not supported. Its improved omega RMSE does not imply a more accurate complete prediction. On all 2254 original T2 fixed future times in the reversal stream, four-board center set-error RMSE worsens from **0.371485197m to 0.401729234m**, p95 from0.550842381m to0.594181913m, maximum from1.753767790m to2.064750211m. All605 committed exposures are retained: center set-error RMSE worsens from0.290272455m to0.301494800m. The other six frozen streams remain exactly equal in these new metrics.

The label-free metric uses all four boards in a one-to-one bijection. It is not a per-frame best selected-plate phase score. All permutations, ties, gap values, timewise changes and fixed-segment diagnostics are retained. The original labeled-phase coverage failure remains a failure; this new negative result independently survives that missing-gauge issue.

## All seven fixed-horizon results

| Existing stream | Rows each | T2 four-center RMSE m | Candidate RMSE m |
|---|---:|---:|---:|
| development03 | 2254 | 0.371485197243 | 0.401729234250 |
| dynamic_stage1_01_constant_3.5m_s131071__old | 2398 | 0.230956244651 | 0.230956244651 |
| dynamic_stage1_01_constant_3.5m_s131071__combined | 2293 | 0.203392686729 | 0.203392686729 |
| dynamic_stage1_02_sine_nonreversing_3.5m_s131071__old | 2345 | 0.265091860129 | 0.265091860129 |
| dynamic_stage1_02_sine_nonreversing_3.5m_s131071__combined | 2314 | 0.262394914850 | 0.262394914850 |
| dynamic_stage1_04_alternating_plate_heights_3.5m_s131071__old | 2367 | 0.224341453854 | 0.224341453854 |
| dynamic_stage1_04_alternating_plate_heights_3.5m_s131071__combined | 2320 | 0.199890373104 | 0.199890373104 |

## Internal reset and identity

At control8.53s / exposure8.525s the candidate commits reinit_zero_accepted_corrections. Its basis changes1→2, update_count becomes0, omega becomes0, and the entire state/P is initialized again. The previous accepted_initializations=1 counted only standalone events. This is a real internal reset, not merely a pi/2 label transformation; unchanged external tracking bits do not negate it and do not establish external loss of tracking.

No stored permanent physical plate identifier certifies a new phase gauge after that reset. Continuing or re-choosing the old k would be unjustified. The geometry metric avoids that identity requirement by measuring the whole physical set. Per-basis local first-commit anchors are explicitly unverified labels: candidate uses2 anchors versus T2’s1. Their aggregate fixed-segment RMSE0.529397→0.526983m cannot establish global identity or override the complete-set worsening. Optimal bijection changes at fixed horizon are200→204.

Actual controller four-point output rows are2254→2225; one-point fallback rows135→164. The paired latent-model evaluation retains2254 rows for each variant. Own-recorded-horizon RMSE0.371485→0.372785m uses different2254/2225 denominators and is not the primary paired comparison. All68 original source shot times remain, including6 with no T2 four-point comparison horizon.

## Which error component increased?

Exact squared-distance identity decomposes complete-set error into centroid x/y/z, alternating-radius mismatch, angular alignment of the matched radial vectors, and alternating-height mismatch. This identifies error components, not a uniquely proven source-code cause.

| Forecast contribution, mean square m² | T2 | Candidate | Change |
|---|---:|---:|---:|
| centroid_x_m2 | 0.066197659538 | 0.081921480546 | +0.015723821009 |
| centroid_y_m2 | 0.045259886892 | 0.054142450917 | +0.008882564026 |
| centroid_z_m2 | 0.000861623506 | 0.001053132487 | +0.000191508981 |
| radius_mismatch_m2 | 0.003273151920 | 0.001698438313 | -0.001574713607 |
| angular_alignment_m2 | 0.022404089078 | 0.022568087045 | +0.000163997967 |
| alternating_height_m2 | 0.000004840838 | 0.000002788343 | -0.000002052495 |
| total_m2 | 0.138001251771 | 0.161386377651 | +0.023385125880 |

The increase is dominated by predicted centroid position: forward/world-x, then lateral/world-y. Radius mismatch improves; angular contribution changes only slightly; alternating height is tiny. Mean signed centroid x bias is+0.240223→+0.262474m. This does not by itself prove a camera-calibration or transform bug.

Same-time strata, fixed by the actual reset: before8.53s both740 rows give0.427129→0.422159m; after8.53s both1514 rows give0.341000→0.391356m. Exposure strata likewise use the same8.525s cutoff and retain208/397 rows on both sides. No favorable stage or sample was selected.

## Validation and artifacts

- 14 pure geometry/lifecycle tests passed, including permutation invariance, correct full quarter-turn reparameterization, a wrong theta-only quarter turn, collapsed predictions, wrong normals, missing/nonfinite geometry and authoritative versus speculative reset counting.
- Seven streams / two variants:32553 logged four-point inputs and69405 original ordinary iterations reconstructed from actual committed states; maximum component difference8.88e-16m.
- Initial reconstruction assertion about a perfectly stationary ego origin failed before geometry aggregation. Original failure/script/seal remain. Revision02 uses each observed source origin as documented; no algorithm/input change.
- Contribution decomposition maximum absolute identity residual2.66e-15m².
- CONTRACT.md and its temporal amendment preceded new aggregates. PRE_EVALUATION_SEAL_REV02.json binds the evaluator, initial failure, contract, pure tests and all read input identities.
- RESULT.json, ERROR_CONTRIBUTIONS.json and results/<stream>/ contain all summary and row evidence. See LIMITATIONS.md for the unexercised generic missing-anchor handling issue.

No new rendering, inference, controller run, threshold selection, candidate change or production replacement was performed. Retain the failed candidate and continue engineering against the separately authorized target platform and real-image evidence.
