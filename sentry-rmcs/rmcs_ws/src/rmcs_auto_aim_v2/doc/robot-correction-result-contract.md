# Failed robot correction must not become a fresh observation

This follow-on fixes a pre-existing RobotModel/Tracker result-contract defect. It was not introduced by the ordered-frame gate. The gate correctly ordered the frame, but previously had no reliable correction-success signal to distinguish an old predicted robot model from a genuinely updated one.

## Confirmed counterexample

After 36 single-plate frames converge a four-plate robot model, provide two same-genre current 2D detections: a wider rectangle that really fails PnP, and a plate translated 500 pixels that really passes PnP. Only the second plate supplies a 3D pose (id 1). Both 2D detections pass the existing color/bounds filters. The EKF rejects all candidate updates; fallback initialization selects the wider rectangle and fails. Passive review instrumentation confirmed accepted_updates=0, init_success=0, old_updates=35.

The previous void correct() discarded the initialization result. Tracker then advanced robot_stamps regardless, returned the retained four-plate model as observed=true, and the event consumer could release firing inhibition. The regression reproduces this with the actual PnP, Tracker, ordered result consumer and FireController: measured gimbal stays at the old aligned yaw near zero, while the current valid plate has yaw -0.254694 rad, yet the before version shoots.

These geometries are regression inputs, not new runtime heuristics. No width rule, association threshold, detector setting, timestamp window, or firing gate is loosened.

## Small contract repair

The public RobotModel::correct declaration is [[nodiscard]] so callers cannot silently discard correction status. It returns true only when at least one EKF measurement update is accepted, or current-frame reinitialization succeeds. Both reinitialization paths propagate init's actual bool result; no accepted update and failed init returns false.

On false, Tracker erases that robot model and its observation stamp, then continues. The model was already predicted, so keeping it at the old timestamp would predict the same elapsed interval twice next time. Erasing it also prevents stale convergence/covariance from masquerading as a fresh current observation. Existing legal current-3D direct fallback remains available and is treated as a genuine current observation. After reacquisition, ordinary complete single-plate observations can reconverge into the full robot model.

The one other repository caller, tool/cxx/test_robot_ekf.cpp, also discards a failed model and returns to its existing initialization path. Outpost and rune APIs are unchanged.

## Integration and tests

This is an incremental patch against the parent's already-integrated observation-events source. Existing continuity/model-shape test registrations and revised safety-boundary documentation are preserved. Do not replace them with the older delivery package.

Recompile robot.cpp, every correct() caller, and affected targets together. Return types do not distinguish C++ linker symbol names here: linking a new bool caller to an old void object can silently link but is invalid. The fixed test build explicitly recompiles both robot.cpp and tracker.cpp, and the new regression test, against the new header.

The regression keeps the old measured gimbal angles while checking the corrected output. It requires a real current one-plate fallback, no stale four-plate restamp, tracking without shooting at the old angle, shooting after actual new alignment, correct bool results for successful updates/failed and successful rebuilds, and later full-model reconvergence. The before/after fixture compiles unchanged except that the legacy-before build omits assertions against the formerly void API. Before is expected to exit 1 at the stale-four-plate assertion.

Production Clock remains std::chrono::steady_clock. New regression and existing model tests are built with ASan/UBSan, and strict g++ syntax checks precede builds because clangd/clang-tidy are unavailable. This evidence does not establish physical-robot occurrence or complete ROS integration. Existing ROS/deployment/watchdog boundary documentation remains applicable.
