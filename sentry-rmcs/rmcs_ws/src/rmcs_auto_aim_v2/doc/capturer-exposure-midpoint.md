# Hard-sync exposure midpoint duration

The hard-sync capturer contract is an IMU pose at the exposure midpoint (README
input-interface section). `Hikcamera::open_and_configure` supplies the configured
`exposure_us` to MVS `ExposureTime` and selects Line2 `ExposureStartActive`.
`signal_callback` queues the received board timestamp and local receipt time.
`consume_frame` takes its IMU snapshot at `board_timestamp + half_exposure_time_`.
Before this change, that member was initialized to the entire configured exposure.
This change divides the configured exposure by two before converting to BoardClock.

BoardClock ticks are 0.25 microseconds. A 2000 microsecond exposure previously
added 8000 ticks; it now adds 4000 ticks. This corrects the source midpoint
contract. Electrical edge polarity, pulse/line delay, SDK exposure readback,
board/host clock alignment and actual exposure phase still require independent
hardware measurements. In particular, the native sentry hardware registers GPIO
falling-edge capture, and the exact edge-to-exposure alignment is not established
by this arithmetic test.

The existing host `CameraFrame::exposure_timestamp` remains the exposure-signal
callback receipt time. This patch does not claim that it is a calibrated host
midpoint, and does not retime the host clock or compensate transmission latency.
The source's fallback capture branch uses reception time minus `delay_ms` and
is unchanged. Repository `autaim/sentry_autoaim_cam.yaml` and its 80 fps profile
select fallback mode; this patch has no effect on that path. The headless
benchmark also bypasses native capture and supplies its own frame timestamps
and pose, so no benchmark score difference can be attributed to this change.

## Regression

Run from this package in the complete repository:

```sh
python3 test/capturer_exposure_midpoint_contract.py
```

For a standalone package, pass
`--board-clock-header /path/to/real/rmcs_msgs/include/rmcs_msgs/board_clock.hpp`.
Python 3 and g++ are required. No ROS, camera SDK, downloaded dependency, device or service is
used. The test extracts the actual production member initializer, compiles it
with the real BoardClock header under warnings-as-errors and UBSan, and checks
eleven finite, nonnegative durations with independent literal expected ticks.
They include 2000/8000 microseconds, odd 2001 microseconds, and fractional-tick
midpoints: 0.25/0.75/1.25 microseconds yield 0/1/2 ticks. The existing
`duration_cast` truncates toward zero (down for these nonnegative inputs).
Nonfinite, negative or out-of-range exposure validation is not introduced by
this patch; the test does not claim coverage or safety for those inputs.
It also statically verifies the configuration/consumer/IMU-interpolation call
chain. It is not a full capturer compilation or a runtime callback test.
The same contract fails against the unchanged source and passes after the fix.
