#!/usr/bin/env bash
# Current lightweight board only. Recreate controllers with outputs disabled.
set -euo pipefail
profile=$(cd "$(dirname "$0")" && pwd)
rig=$(dirname "$profile")
connected=0
for device in /sys/bus/usb/devices/*; do
    if [ -r "$device/serial" ] &&
       [ "$(cat "$device/serial")" = D4-B14D-9BA6-62BD-82C8-8C87-0F94 ]; then
        connected=1
    fi
done
if [ "$connected" -ne 1 ]; then
    echo "Current lightweight C board not connected; profile not started." >&2
    exit 1
fi
source_commit=$(docker image inspect \
    -f '{{index .Config.Labels "org.polarbear.autoaim.source"}}' \
    polarbear/rmcs-autaim:079a7fe-20261012)
if [ "$source_commit" != 079a7fe29966fe467630f0c4ab8c3ed075edaad9 ]; then
    echo "Expected pinned auto-aim image is missing or differs." >&2
    exit 1
fi
docker stop -t 2 aa_cam sentry-rmcs >/dev/null
cd "$rig"
args=(-f docker-compose.yml -f deployment_20261012/compose.override.yaml)
if [ -f data/current_board/axis_calibration/current_board.calibrated.yaml ]; then
    docker run --rm -v "$rig/data:/data:ro" --entrypoint python3 \
        polarbear/sentry-rmcs:3.3.0b1 -c '
import hashlib, json, pathlib, yaml
p = pathlib.Path("/data/current_board/axis_calibration")
c = (p / "current_board.calibrated.yaml").read_bytes()
j = json.loads((p / "axis_calibration.json").read_text())
assert j["board_serial"] == "D4-B14D-9BA6-62BD-82C8-8C87-0F94"
assert hashlib.sha256(c).hexdigest() == j["controller_config_sha256"]
g = yaml.safe_load(c)["gimbal_controller"]["ros__parameters"]
assert g["enable_output"] is False and g["yaw_output_sign"] == g["pitch_output_sign"] == 0
assert 0 < g["yaw_upper_limit"] - g["yaw_lower_limit"] <= 1.5707963267948966
assert 0 < g["pitch_upper_limit"] - g["pitch_lower_limit"] <= 1.5707963267948966
'
    args+=(-f axis_calibration/mechanical.override.yaml)
fi
docker compose "${args[@]}" up -d --force-recreate \
    camera-gimbal vision-sensors axis-calibration vision
