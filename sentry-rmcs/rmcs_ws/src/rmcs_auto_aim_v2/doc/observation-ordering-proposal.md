# Ordered observation events and fire-inhibited coast

Implemented on top of the output-safety/degraded-alignment and single-observation continuity changes. This is a source-level safety fix, not evidence that the identified sequence occurred on a robot.

## Input contract

All exposure stamps share the production `std::chrono::steady_clock` domain. A frame is eligible only when its exposure is positive, not in the future, no older than the inclusive 100 ms observation window, and strictly newer than this gate's last accepted exposure. Validation precedes high-water-mark changes. Invalid/future frames cannot reserve a later timestamp and block subsequent genuine fresh frames.

`OrderedObservationMailbox<CameraFrame>` replaces arrival-order overwrite with one mutex-protected newest-by-exposure slot. Comparing, accepting, and replacing are a single critical section, including concurrent callbacks. At worker consumption the frame is revalidated before any gimbal or AutoAim/Tracker update. A frame that expires while queued is discarded. AutoAim independently repeats exposure-order validation before detector, transform, or Tracker processing for direct/replay callers.

The marks are owned by the pipeline instance and never reset because an old frame arrives. There is no runtime bypass switch. Reusing a different/non-monotonic clock domain requires a new pipeline instance or a separately designed explicit reset protocol; this patch does not silently reset state.

## Producer/consumer contract

`AutoAim::Command` contains `exposure_timestamp`, `observed_now`, and `trackable`.

- Exactly one latest result is published for each successfully completed valid ordered frame, including an empty result.
- `Tracker::observed_selected_target()` describes the selected target in this frame, not total detection counts or the mere existence of a model.
- Direct armor uses its current accepted observation. Selected robot/outpost states must carry this exposure's observation timestamp. Rune explicitly uses `rune_corrected_stamp`, because its prediction timestamp can advance with an icon-only/unsuccessful correction.
- An unobserved retained model is not published as a fresh target. The command is an explicit empty event at the processed frame's exposure.
- Command publication and read use the existing command mutex and unread flag. Latest-only coalescing is safe: a newer actual successful observation may supersede an empty result; an older or duplicate result may never supersede it. A benign duplicate read caused by the existing unread-flag race is rejected by the consumer gate.
- The consumer independently validates exposure freshness/order, then requires observed=true, a non-null target, and exact target/exposure timestamp agreement before adopting the target and releasing inhibition. A valid event with unusable/mismatched model metadata is handled as an empty result.

An accepted newer empty event immediately inhibits firing on the next control tick. It retains the last target and its original timestamp for the existing 100 ms gimbal coast. Silence after that empty event cannot release inhibition. A stale successful event cannot release it. Only a newer valid current observation can restore permission. The final permission is ANDed with the existing manual-shoot gate and the shared finite-solution/actual-alignment safety helper.

A missing camera frame produces no result event and retains the original short-window behavior. At age >100 ms the target and outputs expire as before. Neither empty results nor predictions restamp the retained target.

## Recording, replay, and rune compatibility

The raw recorder is unchanged and still records original exposure/reception/publish stamps. The diagnostic recorder in AutoAim appends `observed_now` after the existing CSV columns, preserving the old `trackable` field's model-existence meaning. Name-based readers remain compatible; exact-column-count readers must accept the appended column. Rejected input frames never reach this post-detector diagnostic recorder.

The raw player already rebases timestamps to `emit_time + (recorded_stamp - recorded_publish_stamp)` and waits until emission. Valid recorded exposure latency remains meaningful to the same 100 ms gate. Future or >100 ms recorded latencies are intentionally rejected. Its pause/loop behavior emits rebased exposures and is a replay convenience, not proof of fresh physical observations. Video playback stamps exposures at current publication time and remains supported. No recorder/player source is modified.

Rune and armor share the input and event gates. Real model tests cover a retained outpost, empty rune, icon-only rune whose prediction timestamp advances without a usable blade correction, and renewed usable rune correction. Mode-selection algorithms and model dynamics are otherwise unchanged. Existing source/mode-switch behavior is not redesigned here.

## Integration

Rebuild producer and consumer together: `AutoAim::Command` layout changed. Apply the Tracker-local patch against the recorded base hash; it preserves the continuous single-armor EKF flow and both Tracker constructor overloads. Production Clock and runtime parameters are unchanged. The headless variant uses its existing explicit simulation clock only in the harness and follows the exact mailbox/result/helper path. New JSON diagnostics expose accepted-frame, result permission, and gimbal/result exposure stamps.

The standalone unit tests compile against the real production steady clock and pass explicit timestamps to gates. They require no fake production clock or ROS executor. The tests use real FireController/trajectory/ShootEvaluator and real Tracker/PnP/outpost/rune implementations. A test-only fopen link wrapper confines the pre-existing rune diagnostic dump to the test fixture directory.

## Verified and unverified

Verified: 66 ordering/event/coast/fire checks, 17 real Tracker/model checks, all with ASan/UBSan; 1922 existing output-safety checks and degraded-alignment regression still pass. Strict standalone `-Wall -Wextra -Wpedantic -Werror` syntax checks precede builds. clangd/clang-tidy are unavailable; g++-14 `-fsyntax-only` is the documented fallback. Standalone CTest passes 2/2.

Headless syntax/build/link passes; its 27 per-file OpenCV enum-deprecation warnings are third-party warnings, with no new project warnings. Eleven deterministic headless ticks verify only three valid frames run inference, rejected exposures cannot change gimbal/result watermarks, and a black frame publishes an explicit empty event. The existing RGB smoke fixture is PnP-rejected under unchanged user parameters, so positive target/fire reacquisition is established by the separate real Tracker and fire-control tests, not this smoke.

Not verified: ROS executor integration/complete component build (local offline subset lacks executor headers and full ROS dependencies; these sources exist in the repository), real camera concurrency under ROS, hardware behavior, and the full frozen scored comparison matrix. No claim of field reproduction or improved shot metrics is made.
