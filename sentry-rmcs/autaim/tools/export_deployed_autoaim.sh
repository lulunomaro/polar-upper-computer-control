#!/usr/bin/env bash
# Read-only export. Never starts/restarts containers or enables motor outputs.
set -euo pipefail
base=${1:-"$HOME/autoaim-handoff"}
container=${AUTOAIM_CONTAINER:-aa_cam}
docker inspect "$container" >/dev/null
mkdir -p "$base"
snapshot=$(mktemp -d "$base/aa_cam_$(date -u +%Y%m%dT%H%M%SZ).XXXXXX")
mkdir -p "$snapshot/ws" "$snapshot/config" "$snapshot/runtime"
: > "$snapshot/capture_status.tsv"

capture() {
    local from=$1 relative=$2
    if docker cp "$from" "$snapshot/$relative"; then
        printf '%s\t%s\t%s\n' "$from" "$relative" captured >> "$snapshot/capture_status.tsv"
    else
        printf '%s\t%s\t%s\n' "$from" "$relative" missing >> "$snapshot/capture_status.tsv"
    fi
}

docker inspect --format \
    '{"name":{{json .Name}},"image_id":{{json .Image}},"image_name":{{json .Config.Image}},"state":{{json .State.Status}},"entrypoint":{{json .Config.Entrypoint}},"command":{{json .Config.Cmd}},"mounts":{{json .Mounts}}}' \
    "$container" > "$snapshot/container.json"
capture "$container:/ws/src" ws/src
capture "$container:/cfg.yaml" config/executor.yaml
capture "$container:/ws/src/rmcs_auto_aim_v2/config/config.yaml" config/tracker_source.yaml
capture "$container:/ws/install/share/rmcs_auto_aim_v2/config.yaml" config/tracker_installed.yaml
capture "$container:/tmp/autoaim/tracking_mode" runtime/tracking_mode
capture "sentry-rmcs:/data/autoaim/ballistic_adjust.json" runtime/ballistic_adjust.json

python3 - "$snapshot" <<'PY'
import datetime, hashlib, json, os, sys
from pathlib import Path
root = Path(sys.argv[1])
captures = []
for line in (root / "capture_status.tsv").read_text().splitlines():
    origin, destination, status = line.split("\t")
    captures.append(dict(origin=origin, destination=destination, status=status))
hashes = {}
symlinks = {}
for path in sorted(root.rglob("*")):
    relative = path.relative_to(root)
    if ".git" in relative.parts or "__pycache__" in relative.parts or path.suffix == ".pyc":
        continue
    if path.is_symlink():
        symlinks[relative.as_posix()] = os.readlink(path)
    elif path.is_file():
        hashes[path.relative_to(root).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
manifest = {
    "kind": "deployed_container_export",
    "captured_at_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
    "capture_status": captures, "files_sha256": hashes, "symlinks": symlinks,
    "live_ros_parameters_captured": False,
    "end_to_end_hit_rate_tested": False,
    "note": "Read-only container copy, including stopped containers. Missing files are not replaced with defaults. Nested Git data and caches are excluded from the archive.",
}
(root / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
PY
archive="$snapshot.tar.gz"
tar --exclude='.git' --exclude='__pycache__' --exclude='*.pyc' \
    -czf "$archive" -C "$(dirname "$snapshot")" "$(basename "$snapshot")"
sha256sum "$archive" > "$archive.sha256"
printf 'Export: %s\n' "$archive"
if [ ! -d "$snapshot/ws/src" ]; then
    echo "Source export failed; see capture_status.tsv. This is not a complete handoff." >&2
    exit 2
fi
