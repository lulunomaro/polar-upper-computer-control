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
docker compose -f docker-compose.yml -f deployment_20261012/compose.override.yaml \
    up -d --force-recreate camera-gimbal vision-sensors vision
