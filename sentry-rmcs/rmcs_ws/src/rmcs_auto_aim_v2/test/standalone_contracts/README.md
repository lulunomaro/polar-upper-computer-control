# Portable production-contract tests (Linux)

This standalone entry reuses ten supplied test translation units and actual
Tracker, Robot/Outpost/Rune/VirtualRune, FireController, TrajectorySolution and
production steady_clock. Four minimal test headers replace ROS logging/ok and
its parameter exception type only. No detector model, CAD, ROS node, fake clock,
network download or private reconstruction workspace is required.

Prerequisites: CMake >=3.22, a C++23 compiler (tested GCC14), Eigen3, OpenCV core /
imgproc / calib3d / features2d / flann, yaml-cpp, and POSIX threads. Dependencies
must already be installed. Linux/GNU-compatible linking is required for the
existing fopen wrappers. This target does not install anything.

From the rmcs_auto_aim_v2 package root:

```sh
cmake -S test/standalone_contracts -B build-contracts -DENABLE_SANITIZERS=ON
cmake --build build-contracts --parallel 1
ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=halt_on_error=1 \
ctest --test-dir build-contracts --output-on-failure
```

If dependencies are in a non-system prefix, pass `-DCMAKE_PREFIX_PATH=/your/prefix`
and provide its runtime library search path as needed. Do not point at an
unknown package/download. All source/package paths derive from this entry.

The tests take seconds after compilation; recorded assertion counts are not
statistical reliability bounds. Leak detection is disabled in the recorded
cloud run due to ptrace constraints, so that run does not prove leak freedom.
These tests do not build ROS component threads, DDS, cameras, hardware or the
complete robot process. CPU-performance and old output-row comparison drivers
from the investigation are not bundled; their reports are historical evidence,
not commands supported by this standalone entry.
