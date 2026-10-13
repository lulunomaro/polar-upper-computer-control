# T1: finite alternative-anchor transactions

## Decision

Reject T1 for closed-loop qualification. The code repairs the two original fixed-input failure chains, but introduces a reproducible legal-reversal regression. This stage remains a checkpoint, not a deployable fix. Continue with a separately preregistered T2 hypothesis; do not alter this source or hide the regression.

## Implemented change

At a mature track, evaluate the unchanged original association plus at most three partial/front-visible alternative anchors on exact copies of the same prior. Compare the same accepted lightbar mask. Substitute only a unique alternative that strictly improves both nonlinear post-fit residual and full-P state-change norm. Commit the entire chosen model. The original 70-degree visibility, 300-pixel innovation, posterior output guard, firing policy and ordinary recovery remain unchanged. No truth or future observation enters the candidate.

The contract and numeric-domain amendment were frozen before behavior replay. Numerical safeguards reject nonfinite/back-camera projections and invalid/ill-conditioned/asymmetric covariances. The forced-original isolation build evaluates speculative trials but always commits the original transaction.

## Positive fixed-input evidence

- Twelve archived camera streams, all evaluated by the combined079a baseline, isolation and actual candidate; old/combined in a stream name denotes its camera-source identity.
- 30,012 baseline/isolation response objects are identical. Independent review checks full prior covariance, trial scoring, accepted observations, and complete post-state/covariance continuation.
- Actual candidate makes 55 substitutions. The 14 original in-correction reinitializations do not recur in these fixed streams. External lifecycle reacquisition is a different event and is not counted as repaired.
- In the original 2<=control_time<22 second scoring window, paired main-model angular-speed mean absolute error improves in 9 streams and is unchanged in 3. On the original reversing combined stream: 2.556 -> 1.763 rad/s.
- At original 4.95 and 6.59 seconds, same-prior alternatives lower both costs, avoid the original +/-6–7 m/s lateral-velocity jump, and the continuously running candidate remains in normal correction on the following frame rather than reinitializing.

Counts of outputs, corrections, substitutions, resets and response changes cover the complete archived 0–25 second stream. Only the explicitly labeled error metrics use the 2–22 second window. More available full-model outputs are not proof of their correctness or improved hits; there was no new closed-loop run.

## Disqualifying regression

In the existing zero-noise and low-noise negative-to-positive 4pi rad/s reversal fixtures, T1 changes frame183's association. In zero-noise scenario0, its same-prior fit improves 115.679 -> 18.078 and motion cost 264.360 -> 107.173, yet the resulting motion is worse:

- Baseline first recovers the correct angular-velocity sign at frame187; T1 at frame193. Delay: 6/36 = 1/6 second.
- At frame185, T1 remains saturated at -8pi rad/s while true velocity is +4pi rad/s.
- Across mature frames, scenario0 mean absolute angular-speed error rises 0.781 -> 1.319 rad/s, and readiness loses two frames. Scenario1/3/4 show analogous degradation.
- Ten of eighteen mathematical scenarios remain exactly unchanged. Four high-noise cases improve whole-window angular-speed averages, but this does not erase transient or tail-window regressions and some center-error increases.

Causal limit: the scalar motion cost prefers closeness to a prior already invalidated by abrupt dynamics. A better single-frame post-fit and smaller state change do not establish correct identity. `LEGAL_REVERSAL_PRIOR_VALIDITY.json` shows earlier frame181/182 residual inconsistency; `CAUSAL_NEXT_OBSERVATION.json` shows that one new observation can also favor the erroneous branch, so mere one-frame delay is not sufficient evidence.

## Tests and evidence

- `UNIT_TESTS.log`: 29 checks with ASan/UBSan (leak sanitizer disabled for the container ptrace restriction).
- `DYNAMIC_COMPARISON.json`: all twelve streams, changed interfaces, paired metrics and known onsets.
- `FIXTURE_COMPARISON.json`: 6498 frames = 18 initialization frames + 6480 corrections, all18 scenarios and all original failures retained.
- Original recorded fixture: 17 checks pass; original lifecycle fixture: 90 checks pass in both isolation and candidate.
- Baseline mathematical diagnostic already has 1406 accuracy assertion failures and 2 final-window readiness failures. T1 has 1405 and 2. Exit0 or the one-count reduction is not accuracy qualification.
- `PREREPLAY_SEAL.json`: 100 source/binary/object/config/input identities checked before replay. This is not a full OS/hardware reproducibility freeze.
- `independent_review/`: independent covariance/selector, response/isolation, full transaction and fixture audit. Audit PASS means evidence consistency, not candidate acceptance.

## Reproduce and scope

The local build entry is `build_candidate.py`, followed by `replay_numeric.py` (checks frozen input and code identities), then `build_fixtures.py`. Original dependency objects, fixture inputs and fixed streams are referenced by recorded absolute identities. `implement_candidate.py` plus `amend_numeric.py` reproduce the T1 source from the frozen original. The compact package is not a self-contained replacement for those archived dependencies.

No frozen baseline edits, renderer, hardware, paid service, Codex operation, main merge or production deployment occurred. Existing source/target and shooting guard are preserved. Persistent external occluder behavior and real-time CPU overhead are unqualified; diagnostic timing is not a production benchmark. All generated physical truth is offline evaluation only, and symmetry-relative phase is not independently verified physical board identity.
