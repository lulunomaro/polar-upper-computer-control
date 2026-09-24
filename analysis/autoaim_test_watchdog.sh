#!/usr/bin/env bash
# Run on the NUC host before a bounded live autoaim test.
# Usage: bash autoaim_test_watchdog.sh DURATION_SECONDS
set -u
sleep "${1:-45}"
if timeout 7 docker exec sentry-rmcs bash -lc \
    'source /opt/sentry_ws/install/setup.bash; ros2 param set /gimbal_controller enable_output false'; then
    echo 'ROS output-off request completed'
elif curl --fail --silent --show-error --max-time 5 \
    --request POST --data '0' http://127.0.0.1:18080/api/autoaim; then
    echo 'web output-off request completed'
else
    echo 'output-off services failed; stopping control container' >&2
    docker stop --time 5 sentry-rmcs
fi
