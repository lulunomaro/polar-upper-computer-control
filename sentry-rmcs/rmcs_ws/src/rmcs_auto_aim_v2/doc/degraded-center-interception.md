# Degraded center-aim armor-plane interception

This candidate changes only high-speed degraded center firing. The prior b950cbbe guarded candidate was rejected after an independent measured-ray combined-error counterexample; the current candidate includes the correction detailed in `measured-ray-review.md`. All work is isolated here. Original source, frozen simulator, source configurations, runs, and unrelated helpers have not been modified.

## Result and integration

- The delivered `04_measured_armor_intercept.patch` applies after `03_observation_acceptance.patch` from the package root, against repository base commit `1517d8df94fae24d1d046049b0106ab91ca8749e`. See the delivery source-patch index for exact base/final bytes. It is not a patch against pristine upstream. Historical experimental patch hashes identify earlier local artifacts, not the delivery patch filename.
- Five production files change: FireController source/header; TrajectorySolution source/header; new header-only `center_intercept.hpp`.
- Standard package test registration is already included by the delivery patch; do not append it a second time. The standalone contract entry below requires no ROS executor transport or private reconstruction workspace.
- Recompile FireController, TrajectorySolution, and the actor/main translation unit that constructs/deserializes FireController::Config. The structures have changed; do not reuse their old objects.
- Known simulation geometry only: `fire_control.muzzle_offset_x: 0.38`, `muzzle_offset_y: 0.0`, `muzzle_offset_z: 0.0`. These are PitchLink/pitch-pivot to muzzle coordinates in metres, X forward, Y left, Z up, rotated by launch yaw/pitch (command for center aiming, available measured pose for the final measured-ray gate). They are NOT the camera-to-muzzle difference (the fixture camera X is 0.24). Camera extrinsics and the target estimator are untouched.
- All new fields default to zero. Old YAML and IParams configs may omit all three. Explicit malformed values still fail; nonfinite values throw at controller construction. Existing required keys remain required.
- Do not substitute 0.38 for unmeasured hardware geometry. This patch intentionally applies the extrinsic only to the degraded interception solve; normal tracking, pre-aim, and disabled-pre-aim center hold retain their original behavior.
- Keep `degraded_angle_speed`, attack window, yaw/pitch tolerances, age handling, and `shoot_delay` unchanged within each ablation. The intercept repair never subtracts an empirical delay. A zero-delay fixture comparison must be labeled separately from the production delay configuration.

## Geometry and time model

There are three distinct locations: pitch pivot, rotating muzzle origin, and intended target plane. Target points already live in pivot-centred world-oriented coordinates. At candidate launch orientation, muzzle origin is Rz(yaw) Ry(command_pitch) times the explicitly configured own-gun offset.

The center-aim direction is solved to the predicted vehicle center using the real, unchanged semi-implicit trajectory model (gravity 9.81, drag 0.003, integration step 5 ms). The new optional muzzle solve iterates origin and launch angles to consistency. A zero offset calls the old point solver directly and preserves its arithmetic.

For every candidate armor index:

1. Start at a near radial-plane flight-time estimate, used only as a seed.
2. Predict target state at observation age + configured shoot_delay + candidate flight time.
3. Solve the center-aim launch direction toward that predicted center, including configured own-muzzle translation and existing yaw/pitch corrections.
4. Construct the individual armor's vertical radial plane from the predicted vehicle and armor centers.
5. Intersect the SAME ballistic launch trajectory with that plane. Horizontal travel is n·(armor-origin) / n·horizontal_direction; the existing integrator returns time and height at that travel. This is neither center-endpoint time, Euclidean distance divided by speed, a sphere hit, nor a new trajectory aimed at the armor.
6. Repeat until flight time changes by less than 1 microsecond, with a bounded 16 iterations. Reject back-facing, behind-muzzle, grazing, invalid, or nonconverged candidates. Select the front-plane candidate with minimum absolute in-plane lateral error.

For `solve_center_intercept`, `CenterIntercept::launch.fly_time` is the center endpoint time; `CenterIntercept::fly_time` is the armor-plane contact time. They intentionally differ. For `solve_measured_intercept`, the launch is a supplied fixed ray with no center endpoint time (`launch.fly_time` remains zero); always use the separate `fly_time` for armor contact. Tests compare times only along the same launched ray.

Firing retains the converged COMMAND contact's width/height gate and the pre-existing actual gimbal ShootEvaluator gate. It now ALSO requires a separate fixed MEASURED launch ray's future-plane contact to fit the same configured width/height budget. This prevents near-edge command error and permitted gimbal error from each spending an independent full physical allowance. The measured ray uses available State yaw/pitch and the correspondingly rotated muzzle origin, with no duplicate command-calibration offset. Plane-local width replaces the old unprojected board-center distance to the center ray. Vertical overlap is checked on the real center-aim arc at armor contact. There is no time/phase widening, threshold increase, removed safety gate, or fabricated velocity feedforward. If interception fails, the original center-tracking fallback remains, with firing inhibited.

## Verified local tests

For current delivered correctness tests, run the Linux standalone entry from the package root:

```sh
cmake -S test/standalone_contracts -B build-contracts -DENABLE_SANITIZERS=ON
cmake --build build-contracts --parallel 1
ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=halt_on_error=1 ctest --test-dir build-contracts --output-on-failure
```

Prerequisites and the exact logging-only shim boundary are documented in `../test/standalone_contracts/README.md`. The ten current production tests include center interception, measured-ray combined-error, output safety, real Tracker/PnP/model contracts and single-armor continuity. They use production steady_clock.

The investigation's before/after output-row comparisons and CPU timing drivers are historical evidence retained by the authors, not files shipped by this delivery. Old `run_tests.sh`, `run_measured_gate_tests.sh`, `run_regressions.sh`, `run_guard_regression.sh` and `run_cpu_cost.sh` references are not package commands. No claim is made that this delivery independently reproduces those historical datasets. Leak detection was disabled because of the original environment's ptrace limitation; no leak-check pass is claimed.

Results:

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

State yaw/pitch currently comes from the available exposure-associated gimbal snapshot. This is not a real-time or future muzzle-pose guarantee, and no future own-pose or muzzle-velocity information is invented. The package default executor config is 1000 Hz; the captured user config is 100 Hz. Final CPU checks use identical target inputs and a shared firing-eligible measured-pose table across all variants. In the paired run, the 0.38 m candidate reached 6.107 ms wall time and 4.320 ms thread CPU time; an earlier final-code run reached 28.466 ms wall time. These observations exceed the 1 ms / 1 kHz slot, so 1 kHz production/hardware operation is not validated. The measured-ray gate is retained; no safety or convergence protection is removed for speed. See `cpu-cost-check.md` for the retained timing distributions, branch counts and historical-coverage caveats.

The frozen-scene ablation/matrix must be completed and reviewed before integrating this candidate. Use the zero-offset candidate to isolate contact-surface timing from the known-simulation-muzzle candidate, and label shoot-delay variants separately.
