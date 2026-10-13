# Distorted projection Jacobian and posterior output readiness

The robot EKF uses `cv::projectPoints` with `(k1, k2, p1, p2, k3)` distortion for its forward pixel observation. Its linearized derivative must include the same radial/tangential distortion. `utility/math/projection_jacobian.hpp` implements that chain and retains the existing ROS/OpenCV axis transform and minimum depth. Zero-distortion derivatives are unchanged.

A correct derivative can change the numerical path through an existing bad-association sequence. A recorded counterexample reached ten accepted corrections with a very small XY covariance, yet had an inconsistent final projection and the wrong signed angular speed. The previous output-readiness test accepted that state. The detector/correction pipeline itself was still providing current observations.

The additional output-readiness check:

- Runs after all sequential EKF corrections
- Checks every lightbar whose actual update returned true, including earlier lightbars moved by later updates
- Excludes lightbars rejected by the existing update gate
- Scales four-coordinate squared residual by the existing pixel observation variance
- Uses the fixed chi-square(4, 0.99) magnitude `13.2767041359876` as a consistency bound
- Does not change state, covariance, update count, noise settings, correction acceptance, observation time, or firing rules
- Does not discard a track or restore a prior-error gate
- Clears on initialization, empty/failed corrections, or nonfinite/invalid consistency input
- Allows the existing direct-observation fallback while the full model becomes consistent

The bound is not a calibrated chi-square hypothesis test or a promise of a 1% false-rejection rate. The posterior was fitted to these measurements, and its residuals are correlated. Broad field calibration and closed-loop evaluation remain necessary.

## Tests

Use a C++23 compiler, Eigen, OpenCV and yaml-cpp already installed locally:

    python test/tracker_projection/run.py --include-prefix /usr --library-dir /usr/lib/x86_64-linux-gnu --build-dir /tmp/tracker-tests --model --sanitizers

For an offline dependency bundle, point `--include-prefix` to its `deps/usr` and set `--library-dir` to the actual runtime libraries. Nothing is downloaded. The runner performs warning-as-error syntax checking before compilation, then ASan/UBSan tests. CMake is also available under `test/tracker_projection/`.

Coverage:

- The distorted Jacobian against OpenCV finite differences, zero distortion, tangential distortion and invalid/depth boundaries
- The consistency helper's energy boundary, invalid variance, each nonfinite residual coordinate, and the actual counterexample's two accepted lightbars
- Production RobotModel stationary and ±4π rotation sequences with identity and rotated camera poses, including one/two-armor visibility changes
- The recorded bad-association/readiness event and subsequent clean recovery
- A rejected extra lightbar must change neither state nor the readiness of genuinely accepted observations
- Empty correction and reinitialization must not retain an old ready flag

`fixtures/initial_association.json` contains archived detector corner coordinates, detected colors and exposure-time own-camera poses. It deliberately retains rejected DARK detections to verify that they are not treated as accepted BLUE target observations. It includes the original runtime robot-noise configuration and configuration SHA. The runtime configuration differs from `RobotModel::Config{}` defaults; using defaults does not reproduce the same trajectory. No target truth enters this regression fixture or production code.

## Scope

This offline regression does not establish full closed-loop, ROS integration or hardware performance. Angular-velocity accuracy under acceleration remains a separate limitation; this patch does not tune process noise. The distortion derivative and output-readiness guard must be used together.
