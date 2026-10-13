# Control-output safety regressions

This change keeps the existing inclusive 100 ms observation-age window and target-selection algorithms. It ensures that a control tick without a valid fire solution cannot reuse an earlier tracking, shooting, direction, or feedforward output.

## Production behavior

The component and offline headless adapter use `kernel/command_safety.hpp`:

- Nonpositive, future, and older-than-100-ms timestamps fail closed.
- Missing targets, failed solves, nonfinite solutions, and nonfinite measured gimbal angles produce false tracking/shooting/pre-aim, invalid directions/angles, and zero feedforward.
- Manual shooting permission gates the current result and its visualization.
- Fresh targets remain available after a solve failure, permitting subsequent recovery.
- Missing observations retain the existing bounded coast behavior. The main fix does not turn every missed detection into immediate loss of gimbal control.

The high-speed degraded center-aiming branch additionally requires the supplied gimbal yaw and pitch to pass the existing ShootEvaluator. The component currently supplies an exposure-time quaternion snapshot; setting the evaluation timestamp to now does not turn it into a live actuator measurement. Predicted armor/ray intersection alone is insufficient. This alignment check is unconditional. The earlier `require_stable_command` YAML key is not a declared FireController Config field and must not be relied on as an active safety feature.

## Standard workspace tests

Build the normal ROS workspace with tests enabled:

```sh
colcon build --packages-up-to rmcs_auto_aim_v2 --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select rmcs_auto_aim_v2 --ctest-args -R 'test_(control_safety|degraded_alignment)$' --output-on-failure
colcon test-result --verbose
```

Both executables are registered by `test/CMakeLists.txt`. They compile against the production `std::chrono::steady_clock` alias, enforced by static assertions. They do not use `Clock::set`, simulated time overrides, sleeps, the detector, or an actuator.

- `test_control_safety`: real FireController, TrajectorySolution and ShootEvaluator; successful output followed by actual unsolvable trajectories; repeated fresh failures; 100 ms boundaries; invalid timestamps; finite-output validation; manual release; cleared feedforward; recovery; bounded-coast and separate revoke-policy primitives.
- `test_degraded_alignment --expect-safe`: rotating four-armor fixture above the degraded threshold. The real ballistic flight time places the front armor on the center ray at impact. Yaw-only, pitch-only and combined misalignment must inhibit fire; aligned armor crossing must remain permitted; alignment without armor crossing must remain inhibited.

The optional `--expect-unsafe` test mode is solely for reproducing the original degraded-branch defect against unpatched source. The CTest target always selects `--expect-safe`.

## Verification scope

The focused tests passed with production Clock, g++-14 warning-as-error syntax/build checks, AddressSanitizer and UndefinedBehaviorSanitizer. Local offline validation still substituted only unavailable ROS logging/exception headers; it did not substitute the safety or fire algorithms. LeakSanitizer was unavailable in that environment.

The modified headless entry point also compiled/linked and produced safe no-frame outputs. This is not a complete ROS Component or hardware test: the local offline test subset lacked the executor headers and full ROS dependencies. The repository itself contains executor and message sources. Run the full workspace tests above before deployment.

A producer-local 100 ms timeout requires the producer's update loop to keep running. The final command receiver needs an independent dead-producer watchdog; read-only downstream review found bridge hold/glitch fire clearing, a 300 ms shoot-controller timeout, and a 100 ms board-bridge watchdog. Those receiver paths were not built or exercised end-to-end here.
