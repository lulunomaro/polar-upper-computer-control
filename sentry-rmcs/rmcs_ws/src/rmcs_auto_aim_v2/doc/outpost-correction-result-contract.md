# Outpost accepted-observation contract

## Confirmed defect and compatibility boundary

The old `OutpostModel::correct` returned `void` even when its existing XY gate rejected a valid 3D detection. `Tracker` then unconditionally advanced `outpost_stamp`. The added observation-result path could therefore treat an unchanged old three-plate estimate as a current accepted observation. This is an older correction-result contract defect, not a defect unique to the observation-order gate.

A production-Clock / real-PnP regression trains 150 stationary frames, then moves the detected plate by 300 pixels. Both PnP solutions succeed; the model rejects the new position. Before this patch, the completed result says observed and the actual fire controller still shoots at the old measured gimbal angle. After this patch it says unobserved, keeps the old consumer target's original timestamp for the existing 100 ms coast, and inhibits shooting. Seventeen successive rejected observations cannot renew that cache. A subsequent in-gate correction immediately restores the retained full model, without unnecessary reconvergence.

This change does not change the XY association threshold, configured timeout, process noise, or explicit single-plate tracking mode. It does not change the downstream watchdog contract documented elsewhere.

## Two clocks, one accepted-observation decision

- `outpost_stamp`: model state/prediction exposure time. Each prediction starts at the preceding state time, even after a rejected correction.
- `outpost_corrected_stamp`: last current observation actually accepted by initialization or correction. Only this stamp grants `observed_selected_target` and renews the configured observation timeout.
- The model's existing private `last_correct_timestamp` remains a production wall-clock lease. It is updated only after a successful finite correction. Its existing 500 ms divergence safeguard remains effective.

`OutpostModel::correct` is now `[[nodiscard]] bool`. False covers nonfinite input, the existing XY rejection, and a nonfinite committed posterior. Ordinary finite XY rejection keeps the internal prediction; a failed numerical posterior still makes `diverged()` true and the caller discards it. Callers must check both correction acceptance and divergence. The GUI model tool now reports rejection and checks divergence.

If a rejected prediction becomes unconverged, the same rejected Outpost detection cannot escape through the multi-model direct fallback in that frame. Other eligible devices remain selectable. Explicit single mode retains its existing direct-observation semantics. After the old model expires, a later current valid seed can start a new lifecycle, as before.

## Rebuild requirement

**Cleanly rebuild `outpost.cpp`, its header consumers, `tracker.cpp`, GUI/tools, tests and headless binaries together.** C++ return types may not be encoded in the mangled symbol. A new bool caller linked to an old void implementation is unsafe even if linking succeeds. The previous Robot bool contract has the same requirement. Do not reuse old model object files solely because linking succeeds.

Changed production callers are `src/kernel/tracker.cpp` and `tool/cxx/test_outpost_ekf.cpp`. A full source scan found no other production call to Outpost correction. The shared model-contract inventory is in `model-observation-contract-matrix.md`.

## Verification scope

`test/outpost_correction_contract_test.cpp` uses actual Tracker, OutpostModel, PnP, fire controller, production steady Clock, and the production observation-result consumer helper. It checks the old fixed gimbal angle, rejection/coast, valid recovery, >100 ms repeated rejection, nonzero-rotation state-time integration, observation-time expiry, the real 500 ms wall safeguard, and nonfinite rejection. No detector is mocked into returning success for the real-PnP counterexample.

The long exposure-time integration/expiry cases call Tracker directly with explicit model timestamps and synthetic rotating 3D geometry derived from a real PnP seed. They test the model/Tracker contract; they are not claimed to pass AutoAim's wall-time freshness gate or to be rendered-camera end-to-end evidence. The counterexample/coast/recovery section uses actual wall time.

Standalone build (existing offline dependencies, no download):

```sh
cmake -S test/observation_events -B build/observation-events \
  -DROOT=/path/to/existing/offline/bundle -DCMAKE_CXX_COMPILER=g++-14 \
  -DENABLE_SANITIZERS=ON
cmake --build build/observation-events -j2
ctest --test-dir build/observation-events --output-on-failure
```

The offline bundle must supply the existing dependency include/library directories and minimal headless logging shims. Production source include paths come first, and both new tests assert that Clock is `std::chrono::steady_clock`. Tests isolate mode files and wrap only the existing Rune diagnostic file path. No deployment mode file is changed.

This is local C++ regression evidence. Full ROS/component/camera playback integration and GUI builds are not claimed: the actual local GUI syntax attempt stops at an unavailable installed `rclcpp/node.hpp` dependency. The repository's own headers are present. No clangd/clang-tidy was available; g++-14 syntax-only, strict warnings, ASan and UBSan are the fallback checks.
