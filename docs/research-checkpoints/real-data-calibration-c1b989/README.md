# Pinned real-data calibration audit, 2026-10-12

At 15:51 UTC (23:51 UTC+08:00), main and its latest eight commits were refreshed. Latest was c1b989beff436a71d9839b0413fa7aaf5e4c513b, committed at 15:18:26 UTC. It adds isolated camera-gimbal commissioning and follow logs. This audit reads existing records only; no hardware action or simulation parameter change.

## Independently recomputed

- Positive and reverse camera observer CSVs each have 917 rows spanning about44.96s, 20.3751/20.3718 decoded arrivals per second. Valid optical-flow rows58/917 and600/917, with10/4 reference generations. The observer resizes RTSP frames to720x540. These are neither industrial sensor capture FPS nor detector FPS.
- Positive motors.csv is1,276,918 bytes, Git blob adc3d6afd3a341bff087bfbd69a88b705a2e086b,22,852 mixed rows. Each bounded six-second axis segment has1501 motor feedback rows, approximately250 arrivals/s, all logged online. Maximum within-segment arrival gaps7.66ms yaw/6.89ms pitch.
- The original10degree targets end at8.87695098degree yaw and9.22851447degree pitch. Residual endpoint errors1.12304902/0.77148553degrees are independently reproduced, matching probe_result.json. This is not exact setpoint tracking or a fitted continuous servo model.
- Whole-record average214Hz and1.47s gaps include post-segment waits. They must not be described as active-motion dropouts.

## Source-reported limits, not our hardware qualification

- follow_ready.json reports bidirectional motor probes, inverted-board Rx(pi) compensation and full_extrinsics_verified=false. The negative probe also says camera_quality_gates_motion=false and outputs_off_confirmed=true. These are isolated rig records, not proof of sentry installation equivalence.
- settings verification lists20 Python settings,8 abort and43 isolated C++ checks; performance_test=false. We did not rerun those hardware/HTTP tests.
- Both braking image_fit files reject calibration. Positive has insufficient samples; reverse has46 frames with fitR2=.1489379769 and reason image/encoder agreement insufficient. Its apparent_arrival_delay_s=.11 is an unaccepted search result. Do not replace simulator40ms with110ms.
- Camera timestamps are decoded-frame arrival, motor logger uses receipt monotonic time, and follow logger keeps latest received values. No common exposure-to-command-to-actuation timestamp proof is present in the analyzed files.
- Full camera extrinsics are still unverified. Existing K/D or IMU axis mapping cannot establish camera/gimbal extrinsics on the actual robot.

## Large follow CSV, explicit incomplete coverage

The existing Git file records/follow_20261012T223517/feedback_100hz.csv has Git blob20503f7cce412ada5441d367e21417ca88270496 and22,411,366 bytes. Its commit diff lists61,020 added lines (nominal61,019 data rows); this is metadata, not independently counted raw data. Filename100hz is a logger target, not a measured rate. Its collection directory timestamp has no timezone label; do not infer timezone from its name.

Raw-file fetch reported file-too-large; blob retrieval ended Transport closed. Supported lines1–100 read returned correct SHA but empty content. One local exact-name search and one Library exact-title search found no accessible copy. No further full-size retries were made. To close this gap, provide the original CSV as a file/ZIP or run summarize_follow.py locally against the pinned file and return its stdout. The script verifies the original blob identity first, contains no ROS imports or actuation, and reports sample timing, flags and received-message ages. It has syntax validation only: it has not run on the unavailable original.

## Reproduction

Use the repository at the pinned c1b989 commit. SOURCE_INDEX.json maps inputs to existing repository paths and Git/SHA256 identities; original CSVs are not duplicated by this research commit. Copy those files into inputs/ using the listed local names, then run python analyze_received.py. It only uses the Python standard library and writes RESULT.json. The published result was computed from complete retrieved positive motor and both camera CSVs. follow_logger.py and camera_observer.py are inspected source, never executed.

## Impact on the algorithm research

This new rig response evidence does not change the already frozen detector measurements, camera pose, model objects or original T2 comparison used for pure association analysis. Continue its registered helper, exact isolation and fixed numerical regression gates. Do not silently mix new motor dynamics/axis signs/configuration into those comparisons. Hardware latency/extrinsic transfer qualification remains a separate open gap; it does not permanently block bounded fixed-input algorithm work.
