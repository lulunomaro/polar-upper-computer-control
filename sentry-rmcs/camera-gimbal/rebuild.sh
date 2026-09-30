#!/usr/bin/env bash
set -euo pipefail
PROFILE_DIR="$(cd "$(dirname "$0")" && pwd)"
[[ -d "$PROFILE_DIR/src" ]] || { echo "Copy ros2_ws/src into camera-gimbal/src first" >&2; exit 1; }
mkdir -p "$PROFILE_DIR/ws_install"
docker run --rm --name camera-gimbal-build \
    -v "$PROFILE_DIR/src:/ws/src:ro" \
    -v "$PROFILE_DIR/ws_install:/ws/install" \
    -v "$PROFILE_DIR/ws_install:/opt/sentry_ws/install:ro" \
    -v "$PROFILE_DIR/camera_gimbal.yaml:/camera_gimbal.yaml:ro" \
    -v "$PROFILE_DIR/test_limits.py:/test_limits.py:ro" \
    -v "$PROFILE_DIR/test_imu_frames.py:/test_imu_frames.py:ro" \
    -v camera_gimbal_build_cache:/ws/build \
    -v camera_gimbal_log_cache:/ws/log \
    --entrypoint bash polarbear/sentry-rmcs:3.3.0b1 -lc '
        set -e
        source /opt/ros/jazzy/setup.bash
        export CMAKE_PREFIX_PATH=/opt/librmcs:${CMAKE_PREFIX_PATH:-}
        cd /ws
        colcon build --merge-install --packages-up-to sentry_bridge sentry_control sentry_bringup \
            --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
        colcon test --merge-install --packages-select sentry_bridge sentry_control \
            --return-code-on-test-failure
        colcon test-result --verbose
        source /ws/install/setup.bash
        python3 /test_limits.py
        python3 /test_imu_frames.py
    '
echo "Camera rig build complete; outputs have not been enabled."
