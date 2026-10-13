# Historical pre-07 measured launch-ray correction review

**Historical baseline record:** the correction and 8476 / 3898 results here predate the 07 fixed-yaw pitch correction. The measured-ray safety gate remains, but these counts are not a run of the new package. See [center-waiting-pitch-delivery.md](center-waiting-pitch-delivery.md) for the current semantics, explicitly replaced planned-front expectation and twelve-test registration.

## What the previous tests missed

The prior guarded candidate, patch SHA256 b950cbbe0d51370638d10735e69ab6be7841f6aca8df2660e52f9659dfa53919, must not be treated as the accepted pre-07 measured-ray baseline or the new pitch candidate. Its 8476 assertions covered an exactly aligned gimbal, large alignment failures, geometry and configuration boundaries. They did not combine a near-edge commanded intersection with a still-permitted same-direction gimbal error.

Independent review exposed an invalid composition: the command-to-armor intersection could consume the entire 0.07 m horizontal allowance, while the measured-versus-command alignment gate separately allowed another whole allowance. The final measured launch ray could therefore miss even though both gates passed individually.

The isolated before version reproduces the exact counterexample:

- Distance 2 m; omega -20 rad/s; phase 15π/96; speed 18 m/s; shoot_delay 20 ms; zero muzzle offset.
- Command yaw 0; command-plane lateral error 0.0673701 m.
- Measured yaw -0.0314871 rad remains inside the old alignment gate.
- The independently replayed measured ray's nearest moving-plane lateral error is approximately 0.117783 m. The old candidate nevertheless returned shoot=true.

The old binary run against the corrected assertion exits 1 (`logs/measured_before_red_test.log`). Its 2304-case sweep has 648 shoot commands and 176 configured-window misses.

## Correction

The center-waiting command strategy, command-plane width/height gate and existing ShootEvaluator actual-alignment gate remain. After they all pass, a new `solve_measured_intercept` call uses the available FireController::State yaw and pitch as a FIXED physical launch direction:

- Muzzle origin is rotated using that measured pose, not the command pose.
- No center point-aim trajectory is solved inside the fixed-launch iteration.
- No command yaw/pitch calibration correction is added to the measured ray a second time.
- The target is still predicted at observation age + configured shoot_delay + candidate flight time.
- The same projectile integration intersects the future armor's radial vertical plane and iterates the contact time to consistency.
- Candidate selection minimizes max(abs(lateral)/allowed_width, abs(vertical)/allowed_height), so a candidate inside both bounds is preferred over one that only has small horizontal error.
- Firing additionally requires that measured ray's own contact to fit the single configured horizontal and vertical bounds. The two previous gates can no longer spend independent physical-hit allowances.

The fixed-launch wrapper rejects nonfinite measured yaw/pitch and nonpositive/nonfinite width/height before any target prediction. Instrumented tests assert zero jump_into calls for all of these invalid API inputs. Solver failure remains fail-closed.

## Historical pre-07 executed tests

The historical investigation driver built frozen before-code and corrected-code copies with syntax-first warnings and ASan/UBSan. That driver and before-code copy are not part of this source-only delivery. The delivered `test/standalone_contracts` CMake entry retains the measured-ray test source with the real FireController and independent projectile/rotating-plane oracle. Its new production pitch behavior can change acceptance counts; do not reuse the historical counts below as new results. See [its README](../test/standalone_contracts/README.md) for commands and [the pitch note](center-waiting-pitch-delivery.md) for registration changes.

- Exact 2304-case review sweep: before 648 shots / 176 misses; after 472 shots / 0 misses. All 216 perfectly aligned positive cases are preserved.
- Extended 31104-case sweep: 3898 shots / 0 configured-window misses, including 824 fully aligned positives. Covers positive/negative yaw AND pitch error, ±20 rad/s, 2/4/8 m, three muzzle XYZ offsets, zero and positive/negative command calibration offsets, translating targets, alternate radius/height, and unchanged age/delay compensation.
- 129059 measured-ray test assertions pass.
- The original 8476-assertion suite passed against that pre-07 baseline; its then-aligned phase sweep had 922 accepted firings, zero modeled false positives and zero omitted well-inside crossings. This does not claim that the obsolete planned-front expectation passes against 07.
- The non-degraded output comparison and original safety regressions were rerun in that historical investigation. Their logs remain in its archive, not in this source package.

These are synthetic geometry/ballistic tests, not the frozen physics closed-loop score or hardware hit rate. The oracle and acceptance use the configured 0.07/0.04 m budgets, not a claim that every point lies inside a bare 13.5 cm armor face.

## Geometry allowance provenance

- Production source `src/utility/robot/armor.hpp` defines kSmallArmorWidth=0.135 m; the original Config::yaw_tolerance is 0.07 m.
- The frozen fixture's `armor_visual_v2.py` collision box has half-size (.0015, .0675, .0625) m. Its bare horizontal half-width is therefore 0.0675 m, which differs from the configured 0.07 m by 2.5 mm.
- The active match-engine source `rm_match/match_engine.py` constructs small-caliber projectiles with radius .0084 m. A separate generic harness `Projectile` default in ballistics.py uses .0085 m; these are different source paths and must not be conflated.
- The candidate neither increases the configured 0.07 m window nor adds an inferred projectile radius to it. The fixed plane API models the projectile-center path. No new armor-size or projectile-radius truth is fed into the actor.

The fixture sphere radius can permit contact with a center outside the bare face; nevertheless the configured acceptance is a software budget, not an externally verified universal armor-size rule or full rounded-box collision calculation. Hardware geometry and acceptance still require their own calibration.

## Pose freshness and 1 kHz limit

The production component currently derives State yaw/pitch from the available gimbal quaternion associated with the camera exposure snapshot (`component.cpp` writes gimbal.timestamp from frame->exposure_timestamp). It stamps the control tick separately with Clock::now(). This patch uses that available measured pose; it does not manufacture a future own-gimbal pose or claim a real-time muzzle measurement. Motion between exposure, launch and configured shoot delay remains a modeling limitation. The state does not carry muzzle translational velocity; that is also not introduced by this patch.

The package's `config/executor.yaml` declares update_rate:1000.0. The captured reconstruction `source/executor_user.yaml` has a commented 100 Hz runtime configuration. Both must be distinguished. CPU cost is measured separately with a settled-aligned gimbal so the newly added measured-ray branch actually executes. A 100 Hz function-budget observation is not 1 kHz validation. Neither full production 1 kHz execution nor hardware real-time throughput has been verified.

## Frozen closed-loop model mismatch retained

The actor retains the original `TrajectorySolution` model: hard-coded drag coefficient 0.003, gravity 9.81 m/s² and 5 ms semi-implicit integration. The parent's frozen v3 spherical-projectile physics is configured with no air drag and a 0.5 ms integration step. This known model mismatch is retained in every relevant algorithm comparison; the candidate does not change drag or integration step to improve this fixture's score. Unit-oracle agreement establishes consistency with the production ballistic model, not equivalence to that separate physics model. Closed-loop hit/miss interpretation must also account for this difference, exposure-associated own pose, omitted muzzle translational velocity, and the radial vertical-plane versus sphere/box collision models.
