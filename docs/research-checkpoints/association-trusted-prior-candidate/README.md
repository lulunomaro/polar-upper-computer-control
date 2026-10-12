# T2: prior-consistency-qualified association transactions

## Recommendation

Advance this candidate only to a bounded, independently gated controlled closed-loop comparison. Do not deploy it or call the autoaim fully repaired. T2 fixes the two reproduced association-failure chains on the archived inputs and removes T1's new legal-reversal regression. It retains measurable recovery and error-tail tradeoffs that require the next comparison.

T1 remains independently signed and rejected in its separate checkpoint. No thresholds or original source/target/firing settings were changed between T1 and T2.

## Actual code change

The T1 same-prior finite-anchor transactions are retained: compare unchanged original correction with at most three partial/front-visible anchors, accept exactly the same observed lightbars, require unique strict improvement in both final nonlinear pixel fit and the full prior-P state-change norm, then commit the complete chosen model.

T2 adds one temporal qualification: the existing pre-correction `correction_consistent` must be true before alternate associations can be scored. The previous accepted posterior, not this frame's output or future truth, supplies this value. `predict()` preserves it; init/reinit clear it. If false, the complete original update/recovery executes and commits. The purpose is to avoid treating proximity to an already unsupported motion prior as reliable association evidence. It is not a calibrated confidence probability.

This introduces no extra observation delay or persistent branch history. The same-frame computational bound remains four trials, but a real-time deadline has not been qualified.

## Fixed-input results

All12 original camera streams were replayed with baseline, forced-original isolation and actual T2. Stream names old/combined identify camera provenance; every algorithm is based on combined079a. No rerendering or feedback occurred. Truth is analysis-only.

- 30,012 baseline/isolation complete diagnostic responses and10,800 observed frames are identical; independent review reconstructs full-P costs, nonlinear fit, accepted masks, prior-consistency provenance and complete state/P continuation.
- There are7355 transactions per candidate/isolation variant:7354 for main genre4 and one genre1 transaction (old reversing input,1.81s). The main-model7354 corrections contain47 actual substitutions. In-correction reinitializations: baseline14, T1 zero, T2 three. External lifecycle reacquisition is not included in this count.
- Whole archive0–25s full-model output frames:6657 ->6952, direct fallback706 ->411, empty3437 unchanged. Availability alone is not correctness or hit-rate proof.
- Original scoring window2<=control_time<22s, truth evaluated at exposure time: paired post-correction angular-speed mean absolute error falls in9 streams and is exactly unchanged in3. On the known reversing combined stream:2.556 ->1.872 rad/s.
- At4.95 and6.59s, same-prior alternatives still avoid the original +/-6–7m/s lateral-velocity excursion. Actual T2 remains in regular correction at4.98 and6.62s instead of reinitializing.
- All18 existing translation/reversal/noise/distortion fixtures:6498 frames, including18 initialization frames and6480 corrections. Candidate and isolation state/readiness CSVs are both exactly equal to baseline. All12 nonzero-speed reversal combinations have zero added direction-recovery delay; T1's frame183 substitution and extra1/6s delay are absent.
- Recorded17 and lifecycle90 assertions pass. Existing mathematical diagnostic failures remain1406 accuracy checks and2 late-window readiness checks, exactly as baseline. Exit0 is not accuracy qualification.
- 33 sanitizer unit checks pass; independent full-covariance/selector and causal-prior reviews also pass. LSan is disabled for the container ptrace limitation; ASan/UBSan remain enabled.

## Preserved adverse evidence

The new qualification intentionally gives up some T1 recovery opportunities. In the known reversing combined stream, T2 has a new13.87s reset after a previously inconsistent prior; baseline has2 other resets, T1 none, T2 one. These are different trajectories, not a claim that every baseline reset was independently eliminated without other effects.

Not every precision statistic improves:

- Whole-target vertical motion, old camera stream, frames where both baseline and T2 output a full model: angular-speed MAE0.327115 ->0.352773rad/s, p950.820078 ->0.848155, maximum1.41785 ->1.55805.
- Combined motion, combined camera stream: post-correction angular-speed maximum18.6927 ->19.1458rad/s; common full-output maximum18.5527 ->19.1424.

The detailed files retain all windows and unchanged/worse cases. These limits prevent a general noninferiority, physical-identity or hit-rate claim.

## Formal actor preparation

`build_formal_actor.py` recompiles only T2 RobotModel, with diagnostic trace disabled, and links the unchanged frozen combined079a formal main.cpp and other objects. This is a minimal module rebuild/relink, not a full clean build. Configurations and libraries retain their recorded identities; a research-local dependency symlink preserves the original rpath layout.

The formal candidate binary SHA256 is `e69fbb9eb39bb421458ada703656d7d83446fe0f749fa5bdf28ac612d397e795`. The baseline remains `a35355c8c1f6daccdc55297656e3289520a7adbe3584ddf40145f61ca951a8be`. Use only the actual candidate formal binary for the next controlled test, not isolation or the numeric diagnostic binary.

- Original15-request timing/admission smoke: all response objects identical across baseline/isolation/candidate, with5 real inference calls each.
- Original known camera stream:901 image requests,900 accepted nonzero-exposure inference frames and2501 control ticks per formal variant. Baseline/isolation all21 native fields are identical; baseline also exactly reproduces the original archive's21 native fields.
- All18 functional fields equal the matching diagnostic run for all2501 ticks in all3 variants. Runner identity and two inference telemetry fields differ by design between real detector and numeric injection.
- The first interface-comparison script incorrectly expected inference telemetry equality and outer Python-envelope fields inside native main.cpp, then failed after all native processes completed. Its source/log remain unchanged. A separate read-only scope correction validates the original outputs, without rerunning or changing T2. See FORMAL_INTERFACE_SCOPE_CORRECTION.md and formal_actor/FORMAL_IMAGE_RESULT.json.
- The outer Python actor's episode/control time/should_control mapping is checked against the original archive; this native test did not modify or execute a replacement outer adapter. The controlled-loop validator must preserve and qualify that layer.

## Reproduction and limits

`PREREGISTERED_CONTRACT.md`, the inherited numeric-domain amendment, `INITIAL_IDENTITY.json` and110-file `PREREPLAY_SEAL.json` freeze the T2 policy and input/build identities before first behavior evaluation. `implement_candidate.py` derives source from the explicitly hashed frozen T1 source; `CANDIDATE_SOURCE_ONLY.patch` is the proposed source boundary against combined079a. Build/replay/fixture/formal scripts and full result identities accompany the checkpoint.

The saved dependency objects, original actor/PNG streams, configs and model assets are separately identified; this folder is not a standalone machine image. The Git publication view may redact machine-specific path prefixes with explicit original/published hash mappings; signed original evidence is preserved separately.

No production replacement, main merge, hardware, paid service, Codex operation, new renderer run or changed shooting/source/target configuration occurred. Persistent external occlusion, hardware noise calibration and real-time performance are not qualified. Further work is the controlled formal-actor comparison with original closed-loop input generation and independent scoring, not an unconditional deployment.
