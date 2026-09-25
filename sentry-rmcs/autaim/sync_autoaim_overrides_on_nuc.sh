#!/usr/bin/env bash
# Restore the tested RMCS auto-aim source overlay after aa_cam is recreated.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
SOURCE_DIR="$SCRIPT_DIR/overrides/src"
TARGET_DIR=/ws/src/rmcs_auto_aim_v2/src
STATE_DIR="$SCRIPT_DIR/.state"
STAMP="$STATE_DIR/autoaim_overrides.applied"

test -d "$SOURCE_DIR"
docker exec aa_cam test -d "$TARGET_DIR"
mkdir -p "$STATE_DIR"

source_hash=$(find "$SOURCE_DIR" -type f -print0 | sort -z | xargs -0 sha256sum | sha256sum | cut -d' ' -f1)
container_id=$(docker inspect --format '{{.Id}}' aa_cam)
desired_stamp="$container_id $source_hash"
changed=0

while IFS= read -r -d '' source; do
    relative=${source#"$SOURCE_DIR/"}
    target="$TARGET_DIR/$relative"
    desired=$(sha256sum "$source" | cut -d' ' -f1)
    current=$(docker exec aa_cam sha256sum "$target" 2>/dev/null | cut -d' ' -f1 || true)
    if [ "$desired" != "$current" ]; then
        docker cp "$source" "aa_cam:$target"
        changed=1
    fi
done < <(find "$SOURCE_DIR" -type f -print0 | sort -z)

if [ "$changed" -eq 0 ] && [ "$(cat "$STAMP" 2>/dev/null || true)" = "$desired_stamp" ]; then
    echo "RMCS auto-aim source overlay already installed"
    exit 0
fi

docker exec aa_cam bash -lc \
    'source /opt/ros/jazzy/setup.bash && cd /ws && colcon build --merge-install --packages-select rmcs_auto_aim_v2 --executor sequential'
docker restart aa_cam >/dev/null
printf '%s\n' "$desired_stamp" > "$STAMP.tmp"
mv "$STAMP.tmp" "$STAMP"
echo "RMCS auto-aim source overlay rebuilt and aa_cam restarted"
