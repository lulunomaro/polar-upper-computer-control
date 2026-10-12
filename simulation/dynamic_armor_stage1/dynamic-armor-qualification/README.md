# Dynamic armor fixture qualification, stage 1

This directory supplies an independent scene/plant extension for the six pre-registered RoboMaster sporting-simulation mechanisms. It does not contain actor changes, parameter tuning, real hardware control, native actor executions or rendered camera frames.

## Registered input and interface

The authoritative input is `../autoaim-dynamic-benchmark-stage1/registration/DYNAMIC_STAGE1_PLAN.json`, including its six complete, hashed cases. The implementation reads the stored trajectory values directly. It does not derive new random phases or change amplitudes after viewing results.

- `dynamic_revision.motion.motion_spec(case)` validates and loads a case.
- `sample_at_ns(spec, time_ns)` accepts an exact integer nanosecond timestamp, with analytic unwrapped angle, angular rate/acceleration, vertical displacement/velocity/acceleration.
- `plate_states(spec, time_ns)` returns the four permanent plate identities and their analytic pose and spatial velocity. This is evaluator-only truth.
- `dynamic_revision.scene.create_scene(case)` preserves the v4 geometry/camera return contract.
- `dynamic_revision.scene.target_command(sim, case)` returns a zero target command; no torque servo is involved.
- `dynamic_revision.plant.DynamicBenchSimulation(..., case=case)` supplies the actual prescribed target motion.
- `sim.dynamic_snapshot(time_ns)` reads actual MuJoCo root joints and plate geometry/Jacobian velocities, compares them with the analytic values, and refuses a timestamp different from the actual current tick. Write this only into the environment/evaluator log.

Place this directory, the selected frozen benchmark root and its `vendor` directory on `PYTHONPATH`. Do not overwrite the frozen v4 benchmark modules. The new runner must explicitly import this extension and pass `case=case` when constructing the plant.

## Meaning of motion

All six cases, including the constant-rate control, use the same externally prescribed kinematic target protocol. They cannot be pooled with the old torque-servo benchmark as if only the motion label changed. All source variants receive the same new fixture within each registered pair.

With angular-frequency `k = 2*pi*frequency_hz`, the rate is `bias + amplitude*sin(k*t + phase)`. The unwrapped angle is its integral from zero:

`theta(t) = theta0 + bias*t + amplitude/k*(cos(phase)-cos(k*t+phase))`.

The zero-amplitude/zero-frequency branch has no oscillatory term. Angles are never wrapped in state; rotations are periodic through sine/cosine. Whole-target height is `A*sin(2*pi*f*t + vertical_phase)`; its initial value is allowed to be nonzero. All derivatives use radians/seconds/metres consistently.

Plate order is permanently `front, left, back, right`. The original radial mounts are 0.31, 0.26, 0.31, 0.26 metres; the nominal local center height is 0.10m above the target root. Fixed alternating offsets are +0.025, -0.025, +0.025, -0.025m. High and low physical plates never exchange their identities. Both visual contents and the actual collision box belong to the same moved armor body. The existing inward tilt, original parametric mesh, glyph, lightbars, material and collider dimensions are unchanged.

The entire target, including chassis/gimbal/armor meshes/colliders, moves vertically together. Target rotation and lift continue on the registered time trajectory during death and respawn. Referee eligibility, HP removal, invulnerability and source fire safety remain the original rules. This exogenous motion is a test fixture, not a physically actuated suspension or chassis model.

## Clock and collision order

The simulation owns an integer physics-step counter with 500,000ns per tick. Each step:

1. Sets the target root position and analytic velocity at t0, then runs MuJoCo forward kinematics.
2. Allows the original launch logic to sample the actual own muzzle at t0.
3. Lets the preserved engine capture collision geometry at t0 and advance own-body MuJoCo dynamics.
4. Sets the complete target's analytic t1 pose and velocity and runs forward kinematics before the original projectile collision function runs.
5. Uses the original swept rotating-box collision and referee rules with those exact t0/t1 physical geometry endpoints.

Rendering between steps therefore sees the same actual endpoint state as collision. The original 40ms true/false fire delay, immediate safety inhibit, feeder/judge launch checks, projectile dynamics and UID bookkeeping are reused unchanged.

The preserved swept-box algorithm interpolates endpoint translation and rotation. It does not solve a continuously sinusoidal box trajectory exactly. At the registered maximum 3*pi rad/s and 0.35Hz, the 0.5ms-step angular interpolation error has an upper bound of about 6.5e-7rad, and plate-center chord error is about 1.1e-6m (conservative acceleration bounds). Collision timing near grazing trajectories is not universally bounded by those geometric errors. The diagnostic normal-incidence moving-plate oracle tests verify time of impact to 1e-7s for the tested contacts only.

## Reproduce CPU qualification

Use the already provisioned benchmark Python environment with its pinned MuJoCo/Numpy dependencies. Do not install software or invoke a paid service.

Run from the workspace containing the two registered directories:

```sh
OPENBLAS_NUM_THREADS=1 autoaim-benchmark-repro-timing-v4-latest/.venv/bin/python \
  -m unittest discover -s dynamic-armor-qualification/tests -v

OPENBLAS_NUM_THREADS=1 autoaim-benchmark-repro-timing-v4-latest/.venv/bin/python \
  dynamic-armor-qualification/qualify_dynamic.py \
  --base-root autoaim-benchmark-repro-timing-v4-latest \
  --plan autoaim-dynamic-benchmark-stage1/registration/DYNAMIC_STAGE1_PLAN.json \
  --out dynamic-armor-qualification/evidence/new-unmodified-output
```

The qualifier refuses to overwrite an existing output. It checks all 50,020 physical steps per case plus initial state, emits actual per-plate snapshots on every 10ms control boundary, preserves scene XML and hashes, checks root/floor and armor/chassis clearances, and does not start a renderer or native actor.

## Findings and limitations

- The inherited physical plate box is separated from the target chassis. The initial whole-body vertical amplitude leaves at least 0.02m target chassis/floor clearance.
- An inherited noncolliding rear-cover visual mesh penetrates the chassis radially by approximately 3.722mm. Each cover has four vertices inside the chassis at the checked pose. Its contact masks are zero; it is not a referee collider. This baseline defect is disclosed and retained, not silently fixed to alter recognition. The qualification does not claim that every visible surface is penetration-free.
- This qualification proves scene/kinematic and sampled collision contracts, not detector accuracy, visibility, image photometry, native protocol isolation in an integrated runner, source aim performance or real-time/hardware behavior.
- The native actor must receive only the camera image and unchanged own-state metadata. No dynamic snapshot, target pose, target velocity, plate identity or expected state may be added to the actor request. The integrated runner needs a separate packet-field audit.
- One seed at one distance establishes six mechanisms, not statistical robustness or a general old/new winner.
- Preserve unsuccessful tests and all scored source failures. The first derivative-test attempt failed an overly tight centered-difference tolerance at 4.834e-9 rad/s² residual. Attempt 2 uses an explicitly conservative 2e-8 derivative tolerance for binary64 finite differencing; trajectory constants and implementation were not changed for this correction.

### Additional frozen checks and exact target degrees of freedom

The target's base x/y and both gimbal angles/velocities are also externally locked to zero. Its yaw and added base-z follow the analytic trajectory. Consequently the target cannon's pose may differ from a gravity-loaded, servo-controlled v4 target; this is part of the new common fixture. All red_sentry own degrees of freedom are unchanged. Scene provenance explicitly lists the locked and analytic target joints.

Additional reproducible tools:

- `verify_geometry_inheritance.py --base-root <base> --plan <plan> --out <new.json>` proves that removing only the new lift joint and undoing the registered mounting-height offsets recovers the complete original scene XML, including every mesh, material, collider, source camera and actuator.
- `qualify_contacts.py --base-root <base> --plan <plan> --out <new-directory>` runs 120 evaluator-only injected contact tests across forward/backward extrema and high-acceleration/zero crossings. It compares the engine separately with an independent discrete endpoint-plane oracle and a continuous analytic oracle.
- `derive_velocity_bounds.py --plan <plan> --contacts <contact_oracles.json> --out <new.json>` reports per-case acceleration/lever/step-size bounds. At projectile norm speeds <=250m/s, the largest bound is 0.0092579493m/s. Higher speeds require the script's larger speed-dependent bound.

The 120-contact qualification matches the preserved discrete endpoint contract to 3.82e-12 seconds and 9.88e-13m/s. Its maximum differences from the continuous analytic oracle are 25.72ns and 0.00310742m/s. The original fixed 0.002m/s velocity check failed; its result is retained. The replacement bound is derived from registered acceleration, rotation, geometry and step size, with a separately computed orientation/chord remainder. It is not selected by observed aim results.

For later source runs, retain and flag contacts whose measured normal speed is within that case's bound of the 12m/s referee threshold. Do not claim the finite-step and continuous-trajectory threshold decisions are always identical. This is a numerical-ambiguity audit, not permission to change the referee threshold or recategorize the official discrete result.
