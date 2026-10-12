# Degraded center-aim armor-plane interception

**Version boundary:** the 04 measured-ray correction and its recorded results below are historical, before the 07 pitch correction. The delivered pitch candidate is described in [center-waiting-pitch-delivery.md](center-waiting-pitch-delivery.md). Only the geometry/time section below is updated to the 07 semantics; historical counts and CPU results are not new-package execution results.

The prior b950cbbe guarded candidate was rejected after an independent measured-ray combined-error counterexample; the subsequent 04 baseline included the correction detailed in [measured-ray-review.md](measured-ray-review.md). Original frozen experiments remain historical evidence.

## Historical 04 result and integration (before 07)

- The delivered `04_measured_armor_intercept.patch` applies after `03_observation_acceptance.patch` from the package root, against repository base commit `1517d8df94fae24d1d046049b0106ab91ca8749e`. See the delivery source-patch index for exact base/final bytes. It is not a patch against pristine upstream. Historical experimental patch hashes identify earlier local artifacts, not the delivery patch filename.
- Five production files change: FireController source/header; TrajectorySolution source/header; new header-only `center_intercept.hpp`.
- Standard package test registration is already included by the delivery patch; do not append it a second time. The standalone contract entry below requires no ROS executor transport or private reconstruction workspace.
- Recompile FireController, TrajectorySolution, and the actor/main translation unit that constructs/deserializes FireController::Config. The structures have changed; do not reuse their old objects.
- Known simulation geometry only: `fire_control.muzzle_offset_x: 0.38`, `muzzle_offset_y: 0.0`, `muzzle_offset_z: 0.0`. These are PitchLink/pitch-pivot to muzzle coordinates in metres, X forward, Y left, Z up, rotated by launch yaw/pitch (command for center aiming, available measured pose for the final measured-ray gate). They are NOT the camera-to-muzzle difference (the fixture camera X is 0.24). Camera extrinsics and the target estimator are untouched.
- All new fields default to zero. Old YAML and IParams configs may omit all three. Explicit malformed values still fail; nonfinite values throw at controller construction. Existing required keys remain required.
- Do not substitute 0.38 for unmeasured hardware geometry. This patch intentionally applies the extrinsic only to the degraded interception solve; normal tracking, pre-aim, and disabled-pre-aim center hold retain their original behavior.
- Keep `degraded_angle_speed`, attack window, yaw/pitch tolerances, age handling, and `shoot_delay` unchanged within each ablation. The intercept repair never subtracts an empirical delay. A zero-delay fixture comparison must be labeled separately from the production delay configuration.

## Delivered 07 geometry and time model

There are three distinct locations: pitch pivot, rotating muzzle origin, and intended target plane. Target points already live in pivot-centred world-oriented coordinates. At candidate launch orientation, muzzle origin is Rz(yaw) Ry(command_pitch) times the explicitly configured own-gun offset.

The center-point solver supplies the uncalibrated yaw and pitch seed using the unchanged semi-implicit trajectory model (gravity 9.81, drag 0.003, integration step 5 ms). Its optional muzzle solve iterates origin and launch angles to consistency; the zero-offset point solve preserves the old arithmetic. In 07, that point solution is a seed: a subsequent fixed-yaw solve corrects pitch to the individual armor plane height.

For every candidate armor index:

1. Start at a near radial-plane flight-time estimate, used only as a seed.
2. Predict target state at observation age + configured shoot_delay + candidate flight time.
3. Obtain an uncalibrated center-point yaw/pitch seed for that predicted center, including configured own-muzzle translation.
4. Construct the individual armor's vertical radial plane from the predicted vehicle and armor centers.
5. Keep the seed yaw and use `solve_pitch_for_vertical_plane` to correct pitch for the plane height; then add the original yaw/pitch calibration offsets once. Recompute the calibrated launch trajectory contact with that plane. Horizontal travel is n·(armor-origin) / n·horizontal_direction; the existing integrator returns time and height there. Yaw remains the center-wait yaw, while pitch intentionally changes. This is neither center-endpoint time, Euclidean distance divided by speed, nor a sphere hit.
6. Repeat until flight time changes by less than 1 microsecond, with a bounded 16 iterations. Reject back-facing, behind-muzzle, grazing, invalid, or nonconverged candidates. Select the front-plane candidate with minimum absolute in-plane lateral error.

For the delivered 07 `solve_center_intercept`, `CenterIntercept::launch.fly_time` is the **uncalibrated armor-plane contact time returned by `solve_pitch_for_vertical_plane`**, not the center endpoint time. The subsequent yaw/pitch calibration changes the ray without updating that embedded field. `CenterIntercept::fly_time` is the authoritative armor-plane contact time recomputed from the final calibrated ray; it controls the target-time consistency iteration and may differ from the embedded time. In the historical pre-07 baseline only, `launch.fly_time` came from the center-point endpoint. For `solve_measured_intercept`, the supplied fixed ray still has `launch.fly_time == 0`; always use the separate `CenterIntercept::fly_time` for its armor contact. Tests compare authoritative contact times only along the corresponding launched ray.

Firing retains the converged COMMAND contact's width/height gate and the pre-existing actual gimbal ShootEvaluator gate. It now ALSO requires a separate fixed MEASURED launch ray's future-plane contact to fit the same configured width/height budget. This prevents near-edge command error and permitted gimbal error from each spending an independent full physical allowance. The measured ray uses available State yaw/pitch and the correspondingly rotated muzzle origin, with no duplicate command-calibration offset. Plane-local width replaces the old unprojected board-center distance to the center ray. Vertical overlap is checked on the final calibrated center-wait-yaw, corrected-pitch arc at armor contact. There is no time/phase widening, threshold increase, removed safety gate, or fabricated velocity feedforward. If interception fails, the original center-tracking fallback remains, with firing inhibited.

## Current reproduction entry and historical baseline evidence

For the delivered 07 correctness targets, the Linux standalone entry below is the intended command from the package root. Static preparation has not executed this build or its tests:

```sh
cmake -S test/standalone_contracts -B build-contracts -DENABLE_SANITIZERS=ON
cmake --build build-contracts --parallel 1
ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=halt_on_error=1 ctest --test-dir build-contracts --output-on-failure -j1
```

Prerequisites and the logging-only shim boundary are documented in [the standalone README](../test/standalone_contracts/README.md). The delivered registration has **twelve CTests plus one build-only candidate-output tool**, using production steady_clock. The old ten-test baseline was extended by explicitly replacing the obsolete center-height planned-front expectation and adding the two pitch contracts; see [the complete new registration map and scope](center-waiting-pitch-delivery.md).

The investigation's before/after output-row comparisons and CPU timing drivers are historical evidence retained by the authors, not files shipped by this delivery. Old `run_tests.sh`, `run_measured_gate_tests.sh`, `run_regressions.sh`, `run_guard_regression.sh` and `run_cpu_cost.sh` references are not package commands. No claim is made that this delivery independently reproduces those historical datasets. Leak detection was disabled because of the original environment's ptrace limitation; no leak-check pass is claimed.

## Historical pre-07 baseline results only

**The following 8476 / 3898 counts and other results were recorded before the pitch correction. They do not describe a run of the delivered 07 package.** In particular, the original planned-front expectation is preserved as historical source/helper but no longer registered as the new candidate main. See [the replacement explanation](center-waiting-pitch-delivery.md).

Results from that historical baseline:

- Measured-ray gate: 129059 assertions pass; the independent 2304-case counterexample sweep changes from 648 shots/176 configured-window misses to 472/0 while preserving all 216 aligned positives. A 31104-case combined yaw/pitch/rotation/muzzle/calibration sweep has 3898 shots and zero configured-window misses.
- Center interception: 8476 assertions passed. Uses the actual FireController and TrajectorySolution plus an independently implemented forward trajectory/rotating-plane oracle.
- 3456 phase-sweep cases: clockwise/counterclockwise, moving center, alternating radius/height, three own-muzzle offsets. 922 gated firings, zero modeled false-positive hits, zero omitted well-inside valid crossings. This is a synthetic geometry/ballistic unit matrix, NOT a simulator or hardware hit rate.
- Analytically scheduled front crossings: 1.2/2/4/8 m; radii 0.15/0.31/0.45 m; angular rates -35/-20/0/+20/+35 rad/s; zero and 0.38 m forward muzzle. Front crossing phase is arranged from an independently integrated SAME launch ray, with explicit observation age 30 ms plus shoot delay 40 ms.
- Trajectory tests include oblique target planes and nonzero lateral/vertical muzzle translation. Plane-crossing time agrees with the independent forward replay to 1e-10 s in stationary tests; point-solve height is within the existing approximately 1 mm tolerance.
- Future-at-center-but-not-at-armor board is rejected; board index wrapping leaves the geometry/time unchanged.
- Existing output safety: 1922 assertions passed unchanged. Original degraded actual-alignment test also passes unchanged.
- Extreme low-speed regression: v0=0.05 m/s and plane x=0.1 m. An integrator stopping below its minimum horizontal velocity cannot fabricate a reached-plane contact. The new reached flag is opt-in; legacy solver arithmetic is unchanged.
- Non-degraded regression: 7680 baseline-versus-candidate output rows are byte-identical, covering both pre-aim modes, 60/120-degree windows, stationary/positive/negative sub-threshold spin, three distances, and 128 phases. Candidate has explicitly nonzero XYZ offsets during this comparison, proving normal branches remain unchanged.
- Optional config parsing: old/new YAML; exact production-static-type const IParams&; missing optional keys never call get_double; malformed/NaN optional values; required old key missing/type rejection; optional lookup exception conversion; direct nonfinite extrinsic rejection. Details and production declaration/call chain are in `config-integration-review.md`.
- Nonfinite input checks reject NaN/+Inf/-Inf center coordinates before any prediction; invalid muzzle speed or prediction delay never reaches jump_into. All plane-point/normal coordinates are explicitly checked.
- 6144 finite degraded output rows are byte-identical before/after the final config/finite-input guards. The frozen previous candidate is kept only as a local regression baseline under guard_baseline.

## Limits

Trackable exposes armor and vehicle centers, not full armor orientation/tilt. This is therefore a vertical radial-plane model, not a full arbitrary tilted rigid-body collision solver. The fixture inspected here has vertical armor collision boxes, but hardware plate tilt must not be assumed known. The original ballistic model retains drag coefficient 0.003 and 5 ms semi-implicit integration, whereas the parent's frozen v3 projectile physics uses no air drag and a 0.5 ms step. This known mismatch is documented rather than tuned to the fixture; unit-oracle agreement does not validate equivalence to the closed-loop physics. Neither drag calibration nor continuous-time projectile-model accuracy is established.

Fixed-point convergence is deliberately fail-closed, not guaranteed for arbitrary target speeds or geometry. No simulated enemy pose, phase, distance, plate radius, or collision result is injected into the algorithm. Synthetic test state belongs only to tests. No frozen physics closed-loop score, ROS/component build, hardware test, external publication, or CI pass is claimed by this work.

State yaw/pitch currently comes from the available exposure-associated gimbal snapshot. This is not a real-time or future muzzle-pose guarantee, and no future own-pose or muzzle-velocity information is invented. The package default executor config is 1000 Hz; the captured user config is 100 Hz. Historical pre-07 CPU checks used identical target inputs and a shared firing-eligible measured-pose table across those variants. In that historical paired run, the 0.38 m candidate reached 6.107 ms wall time and 4.320 ms thread CPU time; an earlier final-code run reached 28.466 ms wall time. These observations exceed the 1 ms / 1 kHz slot, so 1 kHz production/hardware operation is not validated. The measured-ray gate is retained; no safety or convergence protection is removed for speed. See [cpu-cost-check.md](cpu-cost-check.md) for the retained pre-07 timings and [the pitch delivery note](center-waiting-pitch-delivery.md) for the separate 07 cost evidence.

The historical 04 integration proposal required frozen-scene comparisons, a separate zero-offset control and separately labeled shoot-delay variants. It is not a statement that the newer 07 experiments or package validation have completed. Current diagnostic-regression and deployment limits are in [the pitch delivery note](center-waiting-pitch-delivery.md).
