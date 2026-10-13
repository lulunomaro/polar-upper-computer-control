# Portable production-contract tests (Linux)

This entry builds fifteen CTest contracts plus two candidate-output tools from the
supplied source. It uses real Tracker, Robot/Outpost/Rune/VirtualRune,
FireController, TrajectorySolution and production steady_clock. Four small
headers replace ROS logging/ok and its parameter exception type only. No detector
model, CAD, ROS node, fake clock, download or private worktree/object is required.

Prerequisites, already installed: CMake >=3.22, C++23 compiler (previous work used
GCC14), Eigen3, OpenCV core/imgproc/calib3d/features2d/flann, yaml-cpp, and POSIX
threads. Existing fopen wrappers require Linux/GNU-compatible linking. This
entry does not download or install anything.

From the rmcs_auto_aim_v2 package root, after resource scheduling permits:

```sh
cmake -S test/standalone_contracts -B build-contracts -DENABLE_SANITIZERS=ON
cmake --build build-contracts --parallel 1
ctest --test-dir build-contracts --output-on-failure -j1
```

For dependencies in an existing non-system prefix, set
`-DCMAKE_PREFIX_PATH=/your/installed/prefix` and its runtime library search path
as needed. All source/package paths derive from this entry. Clean build means
all production objects are rebuilt here; no historical object reuse occurs.

The former `center_intercept` executable is explicitly replaced by `center_pitch`:
its old planned-front expectation describes the center-height behavior corrected
by this change. The original file remains byte-for-byte intact as a shared
independent oracle/helper, and its other applicable contracts run in the new
suite. The nine other old standalone CTests remain; `center_pitch_measured` and
`center_pitch_regression_candidate --fixed` bring the count to twelve. See
[`../../doc/center-waiting-pitch-delivery.md`](../../doc/center-waiting-pitch-delivery.md)
for the complete registration map and why this is a diagnostic regression.

`center_pitch_unchanged_candidate` is built but deliberately not a CTest: its
output alone cannot establish a before/after comparison. The regression source
retains `--before` for a genuine separate baseline build, but this candidate-only
entry never registers that mode and cannot reconstruct a baseline from private
objects. Previously saved old/new evidence is distinct from this package's run.
The standard package's continuity and model-shape registrations remain; model
shape needs OpenVINO and model metadata and is not one of these fifteen tests.

CTest sets `ASAN_OPTIONS=detect_leaks=0` and `UBSAN_OPTIONS=halt_on_error=1`.
Leak detection was disabled in the prior cloud environment due to ptrace
constraints; this configuration does not prove leak freedom. Static CMake
registration inspection does not count as compilation or test execution.

This is not a ROS/full-process, camera, hardware, dynamic gimbal or 1 kHz budget
validation. The 0.38 m muzzle is an explicit test fixture, not a hardware default.
Do not infer deployment readiness from a finite offline suite. No full-package
deployment is recommended. Historical CPU costs increased and are documented in
the delivery note; this entry does not run a CPU benchmark, actor, plant,
inference or rendering.

The muzzle-origin follow-up adds three registered regressions for ordinary
tracking, pre-aim/center-hold, and a reachable short-range solver failure. Its
zero_muzzle_branch_equivalence output driver requires a separate frozen baseline
comparison and is deliberately not a candidate-only CTest. See
[`../../doc/muzzle-origin-branch-consistency.md`](../../doc/muzzle-origin-branch-consistency.md).
