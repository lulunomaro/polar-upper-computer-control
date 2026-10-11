#!/usr/bin/env python3
"""Check source handoff integrity; this does not compile or exercise hardware."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET


def main():
    deploy = Path(__file__).resolve().parents[2]
    manifest = json.loads((deploy / "autaim/offline_source_manifest.json").read_text(
        encoding="utf-8"))
    source = deploy / "rmcs_ws/src"
    errors = []
    for relative, expected in manifest["files_sha256"].items():
        path = source / relative
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            errors.append(f"missing or changed: {relative}")
    for relative in manifest["overlay_files"]:
        if (deploy / "autaim/overrides/src" / relative).read_bytes().replace(b"\r\n", b"\n") != (
                source / "rmcs_auto_aim_v2/src" / relative).read_bytes():
            errors.append(f"overlay mismatch: {relative}")
    for name, expected in (("tracking_mode", "single"),
                           ("tracking_mode.multi_ekf", "multi_ekf")):
        if (deploy / "autaim/runtime" / name).read_text().strip() != expected:
            errors.append(f"runtime mode mismatch: {name}")
    packages = []
    for package in sorted(source.iterdir()):
        if not package.is_dir():
            continue
        if not (package / "CMakeLists.txt").is_file() or not (
                package / "package.xml").is_file():
            errors.append(f"incomplete ROS package: {package.name}")
        else:
            packages.append(ET.parse(package / "package.xml").getroot().findtext("name"))
    config = deploy / "autaim/autoaim_config.yaml"
    if config.read_bytes().replace(b"\r\n", b"\n") != (
            source / "rmcs_auto_aim_v2/config/config.yaml").read_bytes():
        errors.append("tracker config mismatch")
    dockerfile = (deploy / "docker/Dockerfile.autaim").read_text(encoding="utf-8")
    if "git apply" in dockerfile:
        errors.append("Dockerfile still applies historical patches to final sources")
    if "COPY autaim/runtime/tracking_mode /tmp/autoaim/tracking_mode" not in dockerfile:
        errors.append("Dockerfile does not supply runtime mode")
    if errors:
        raise SystemExit("\n".join(errors))
    print(f"Verified {len(manifest['files_sha256'])} file hashes, "
          f"{len(manifest['overlay_files'])} overlays, {len(packages)} ROS packages, "
          "tracker config and both runtime mode fixtures.")
    print("Provenance: offline reconstruction; not a deployed snapshot or hit-rate test.")


if __name__ == "__main__":
    main()
