# Production configuration and nonfinite-input review

**Evidence version:** this records the pre-07 configuration/finite-input review. The relevant configuration declarations and guard source remain in the delivered package, but the historical test execution is not a new-package pass. The 07 pitch behavior and current test registration are described in [center-waiting-pitch-delivery.md](center-waiting-pitch-delivery.md).

## Actual production call and declaration chain

The examined pre-07 configuration call and declaration chain is retained in the delivered package:

- `src/component.cpp`: obtains `const auto& params = rclcpp.params()`, then calls `util::serialize<FireController::Config>("fire_control", params)` before constructing FireController.
- `src/utility/rclcpp/node.hpp`: `RclcppNode::params()` returns exactly `const IParams&`; it does not return a raw rclcpp::Node.
- `src/utility/rclcpp/node.cpp`: that reference is `details->params_adapter`.
- `src/utility/rclcpp/param_adapter.hpp`: ParamsAdapter derives from IParams; `contains(name)` delegates to `node.has_parameter(name)`, and `get_double(name)` uses `node.get_parameter(name).as_double()`.
- `src/utility/rclcpp/node.details.hpp`: constructs the rclcpp Node with `automatically_declare_parameters_from_overrides(true)`.
- `src/utility/rclcpp/parameters.hpp`: the actual SerializableSource specialization for IParams calls the existing typed `get<T>(name)` and converts getter exceptions to expected errors.

The candidate's optional lookup therefore chooses its `source.contains(name)` branch with the *static type IParams*, and queries e.g. `fire_control.muzzle_offset_x`. If absent, it sets the local Config default to 0.0 without calling the getter. The optional keys need no new mandatory parameter declaration. When provided in ROS YAML, use floating-point values (e.g. 0.0), because the existing ParamsAdapter uses `as_double()`; integer-versus-double coercion is not being changed by this patch.

## Historical executed evidence; retained test helpers

`test/center_intercept_test.cpp` includes the real `utility/rclcpp/node.hpp` and statically asserts its params() return type is `const IParams&`. It then explicitly binds a test implementation through `const util::IParams&` and instantiates the same `util::serialize<FireController::Config>("fire_control", production_params)` call. This verifies the actual template-dispatch/static-type path, not just a derived-class convenience path.

The accessor test records every get_double call and asserts that absent optional muzzle keys invoke no getter. Additional cases cover:

- Old YAML with all optional muzzle keys absent; optional defaults remain/reset to zero.
- Partial new YAML containing X only; Y/Z remain zero.
- New optional YAML string and NaN rejected.
- Exact-static-type IParams old/new configs; absent new keys never read.
- IParams optional wrong type and NaN rejected.
- Old required key missing or wrong type through both YAML and IParams remains an error.
- A deliberately throwing IParams::contains implementation returns a config error rather than terminating the noexcept serializer.
- Direct nonfinite muzzle values still fail FireController construction.

The standalone validation does not provide a complete ROS/rclcpp build environment. The repository does contain rmcs_executor component headers; missing local build dependencies must not be described as missing repository source. The production adapter/declaration chain was inspected, and its exact IParams consumer path was compiled and tested; this is not a full ROS/component build or runtime test. No fake rclcpp Node was introduced to make such a claim.

## Additional localized fail-closed corrections

- FireController now rejects nonfinite initial target-center coordinates, zero/overflowing center distance, nonpositive/nonfinite bullet speed, and nonfinite prediction horizon before any clone is advanced. This prevents invalid seconds reaching Trackable::jump_into and its floating-point-to-duration conversion.
- TrajectorySolution's public vertical-plane intersection validates every plane-point, normal, muzzle-offset and launch coordinate. A nonfinite plane-point Z is now explicitly rejected even though Z is not needed to define an infinite vertical plane.
- Existing trajectory `solve()` already validates all initial center coordinates and muzzle coordinates before solving. `solve_center_intercept` therefore rejects invalid initial target directions without prediction.
- Tests inject NaN, +Inf and -Inf on every target-center coordinate and plane-point/normal coordinate, and assert no prediction occurs for invalid initial controller inputs.

Within that historical configuration/finite-input correction, the numerical prediction/intersection equations, thresholds, configured delays, tracking choice, and safety helper were otherwise unchanged. This sentence does not describe the later 07 pitch-solver addition. The delivered `center_pitch` entry still calls the retained optional-configuration and nonfinite-input helpers through the unchanged original test source. The existing non-degraded byte comparison and original safety regressions were rerun, and an additional finite degraded before/after output comparison uses the frozen previous candidate under `guard_baseline/`.
