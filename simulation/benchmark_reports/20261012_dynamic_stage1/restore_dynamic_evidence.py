#!/usr/bin/env python3
"""Restore authenticated, saved dynamic-stage1 evidence; never execute a replay.

Python 3.10+ standard library only. See README.md for the trust boundary.
"""
from __future__ import annotations

import argparse
import contextlib
import gzip
import hashlib
import io
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import stat
import sys
import tempfile
import unicodedata
import zipfile
import zlib
from dataclasses import dataclass, field

SCHEMA = "dynamic-stage1-offline-restore-v1"
FORMAL_ROLES = ("dynamic_baseline_40f7", "dynamic_combined_079a")
NATIVE_ROLES = tuple(f"{role}_repeat{i}" for role in ("baseline_40f7", "combined_079a") for i in (1, 2))
SHA_RE = re.compile(r"[0-9a-f]{64}\Z")
PART_RE = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.-]*\Z")
PNG_RE = re.compile(r"input_frames/([0-9]{6})\.png\Z")
RESERVED = {"CON", "PRN", "AUX", "NUL", *(f"COM{i}" for i in range(1, 10)), *(f"LPT{i}" for i in range(1, 10))}
MAX_MEMBER = 256 * 1024 * 1024
MAX_MANIFEST = 8 * 1024 * 1024
MAX_ARCHIVE_EXPANDED = 2 * 1024 * 1024 * 1024
MAX_TOTAL_EXPANDED = 16 * 1024 * 1024 * 1024
MAX_ACTOR_EXPANDED = 128 * 1024 * 1024
MAX_ACTOR_LINE = 2 * 1024 * 1024
MAX_ENTRIES = 20000
CHUNK = 1024 * 1024
REQUIRED_RECORDS = {
    "case.json", "summary.json", "actor.jsonl.gz", "environment.jsonl.gz",
    "contacts.json.gz", "fire_attempts.json.gz", "fire_transport.json.gz",
    "launches.json.gz", "referee_events.json.gz", "resolutions.json.gz",
    "provenance.json", "scene.xml", "current_source_input.bgr",
    "initial_input.png", "final_input.png", "source/rmcs_stderr.log", "source/tracking_mode",
}
REQUIRED_IDENTITY = {
    "identity/SOURCE_SNAPSHOT.json", "identity/runtime/registration/EXECUTION_LOCK.json",
    "identity/native_qualification/EVIDENCE_MANIFEST_SHA256.json",
    "identity/native_qualification/QUALIFICATION_PASSED.json", "identity/NATIVE_FREEZE_RESULT.json",
}


class RestoreError(ValueError):
    """Invalid, incomplete, ambiguous, or unsafe evidence input."""


def require(condition, message):
    if not condition:
        raise RestoreError(message)


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        require(key not in result, f"Duplicate JSON key: {key!r}")
        result[key] = value
    return result


def strict_json(data):
    def bad_constant(value):
        raise RestoreError(f"Non-finite JSON number: {value}")
    try:
        return json.loads(data, object_pairs_hook=unique_object, parse_constant=bad_constant)
    except (UnicodeError, json.JSONDecodeError) as exc:
        raise RestoreError(f"Invalid JSON: {exc}") from exc


def safe_path(name):
    require(isinstance(name, str) and 0 < len(name) <= 512, "Invalid member name")
    parts = name.split("/")
    require(all(PART_RE.fullmatch(p) and not p.endswith(".") and p.split(".")[0].upper() not in RESERVED
                for p in parts), f"Unsafe or nonportable path: {name!r}")
    require(str(PurePosixPath(name)) == name, f"Noncanonical path: {name!r}")
    return name


def safe_component(value):
    safe_path(value)
    require("/" not in value, f"Expected a single path component: {value!r}")
    return value


def safe_archive_basename(name):
    """User-supplied archive names may be Unicode; archive member paths may not.

    Reject separators, controls, Windows-special characters and reserved names.
    Do not normalize the actual filename used for lookup on the local filesystem.
    """
    require(isinstance(name, str) and 0 < len(name.encode("utf-8", errors="surrogatepass")) <= 255,
            "Invalid archive basename")
    require(name not in {".", ".."} and not name.endswith((".", " ")),
            f"Unsafe archive basename: {name!r}")
    require(not any(c in '/\\:<>"|?*' or unicodedata.category(c).startswith("C") for c in name),
            f"Unsafe archive basename: {name!r}")
    require(name.split(".")[0].upper() not in RESERVED, f"Reserved archive basename: {name!r}")
    return name


def check_archive_name_collisions(names):
    seen = set()
    for name in names:
        safe_archive_basename(name)
        key = unicodedata.normalize("NFC", name).casefold()
        require(key not in seen, f"Duplicate/Unicode-case-overlapping archive filename: {name}")
        seen.add(key)


def sha_string(value):
    require(isinstance(value, str) and SHA_RE.fullmatch(value), "Expected lowercase SHA-256")
    return value


def sha_stream(stream):
    h = hashlib.sha256()
    while chunk := stream.read(CHUNK):
        h.update(chunk)
    return h.hexdigest()


def sha_file(path):
    with open(path, "rb") as stream:
        return sha_stream(stream)


def check_path_collisions(names):
    seen = set()
    for name in names:
        safe_path(name)
        key = name.casefold()
        require(key not in seen, f"Duplicate/case-overlapping entry: {name}")
        seen.add(key)
    for name in seen:
        parts = name.split("/")
        require(not any("/".join(parts[:i]) in seen for i in range(1, len(parts))),
                f"File/directory overlap: {name}")


def read_indexes(paths):
    """Accept public {archives:[{file_name,sha256}]} or packaging test lists.

    local_path, Library IDs, download URLs, and all other fields are ignored.
    """
    result = {}
    for path in paths:
        require(path.stat().st_size <= MAX_MANIFEST, "Index too large")
        doc = strict_json(path.read_bytes())
        rows = doc.get("archives") if isinstance(doc, dict) else doc
        require(isinstance(rows, list), "Index must be an array or contain an archives array")
        for row in rows:
            require(isinstance(row, dict), "Invalid index row")
            name = row.get("file_name", row.get("filename"))
            safe_archive_basename(name)
            if "file_name" in row and "filename" in row:
                require(row["file_name"] == row["filename"], "Conflicting index filename fields")
            require(name.endswith(".zip"), f"Index entry is not a ZIP: {name}")
            require(name not in result, f"Duplicate index filename: {name}")
            result[name] = sha_string(row.get("sha256"))
    check_archive_name_collisions(result)
    require(result, "Empty archive index")
    return result


@dataclass
class Archive:
    path: Path
    expected_sha: str
    handle: object
    zip: zipfile.ZipFile
    manifest: dict
    files: dict
    manifest_bytes: bytes
    authenticated: bool = False

    def authenticate(self):
        if not self.authenticated:
            self.handle.seek(0)
            require(sha_stream(self.handle) == self.expected_sha, f"ZIP SHA-256 mismatch: {self.path.name}")
            self.authenticated = True

    def read(self, name, limit=MAX_MEMBER):
        require(name in self.files, f"Required member missing: {name}")
        require(self.zip.getinfo(name).file_size <= limit, f"Member exceeds read limit: {name}")
        data = self.zip.read(name)
        require(hashlib.sha256(data).hexdigest() == self.files[name], f"Member SHA-256 mismatch: {name}")
        return data

    def json(self, name):
        value = strict_json(self.read(name, MAX_MANIFEST))
        require(isinstance(value, dict), f"Expected JSON object: {name}")
        return value


def inspect_archive(path, digest, stack):
    """Only declared dynamic manifests opt into restoration; other ZIPs are ignored."""
    require(not path.is_symlink() and path.is_file(), f"Archive must be a regular file: {path.name}")
    handle = stack.enter_context(open(path, "rb"))
    z = stack.enter_context(zipfile.ZipFile(handle))
    infos = z.infolist()
    manifests = [x for x in infos if x.filename == "MANIFEST.json"]
    if not manifests:
        return None
    require(len(manifests) == 1, f"Duplicate MANIFEST.json: {path.name}")
    require(manifests[0].file_size <= MAX_MANIFEST, "Manifest too large")
    manifest_bytes = z.read(manifests[0])
    m = strict_json(manifest_bytes)
    require(isinstance(m, dict), "Manifest must be an object")
    if m.get("kind") not in {"actual_raw_evidence", "original_delivered_pngs"}:
        return None
    require(len(infos) <= MAX_ENTRIES, "Too many archive entries")
    names = [x.filename for x in infos]
    check_path_collisions(names)
    total = 0
    for info in infos:
        require(info.orig_filename == info.filename, "NUL/truncated ZIP name")
        require(not info.is_dir(), f"Directory ZIP entries are not supported: {info.filename}")
        mode = info.external_attr >> 16
        require(stat.S_IFMT(mode) in (0, stat.S_IFREG), f"Non-regular/symlink ZIP entry: {info.filename}")
        require(not (info.flag_bits & 1), "Encrypted ZIP entry")
        require(info.compress_type in (zipfile.ZIP_STORED, zipfile.ZIP_DEFLATED), "Unsupported ZIP compression")
        require(0 <= info.file_size <= MAX_MEMBER, f"Oversize ZIP member: {info.filename}")
        total += info.file_size
    require(total <= MAX_ARCHIVE_EXPANDED, "ZIP exceeds expanded-size limit")
    files = m.get("files")
    require(isinstance(files, dict) and files, "Manifest files must be a nonempty object")
    check_path_collisions(files)
    for member_digest in files.values():
        sha_string(member_digest)
    require(set(names) == set(files) | {"MANIFEST.json"} and "MANIFEST.json" not in files,
            f"Undeclared or missing ZIP entries: {path.name}")
    return Archive(path, expected_sha=digest, handle=handle, zip=z, manifest=m, files=files,
                   manifest_bytes=manifest_bytes)


@dataclass
class Group:
    archive: Archive
    qualification: bool
    pair_id: str
    case_sha: str
    roles: tuple
    frames: dict = field(default_factory=dict)
    summaries: dict = field(default_factory=dict)
    pixels: list = field(default_factory=list)

    @property
    def label(self):
        return "native_qualification" if self.qualification else self.pair_id

    def episode_root(self, role):
        if self.qualification:
            return f"native_qualification/{role}"
        return f"formal_results/runs/{self.pair_id}/{role}"

    def destination(self, member):
        parts = member.split("/")
        if parts[0] == "runs":
            require(len(parts) >= 3 and parts[1] in self.roles, f"Unexpected episode: {member}")
            require(parts[2] != "input_frames", "Input frames must be separately bound pixel archives")
            return f"{self.episode_root(parts[1])}/{'/'.join(parts[2:])}"
        if parts[0] == "audits":
            require(len(parts) == 2, "Audit entries must have one filename")
            return f"{'native_qualification' if self.qualification else 'formal_results'}/{parts[1]}"
        if parts[0] == "qualification":
            require(self.qualification and len(parts) == 2, "Unexpected qualification file")
            return f"native_qualification/{parts[1]}"
        require(parts[0] in {"identity", "registration"} and len(parts) >= 2,
                f"Unsupported raw-evidence member: {member}")
        return f"archived_identity/{self.label}/{member}"


def read_group(archive):
    flag = archive.manifest.get("native_qualification_only")
    require(type(flag) is bool, "Missing/invalid native_qualification_only flag")
    roles = NATIVE_ROLES if flag else FORMAL_ROLES
    actual_roles = {n.split("/")[1] for n in archive.files if n.startswith("runs/") and len(n.split("/")) >= 3}
    require(actual_roles == set(roles), f"Incomplete/unexpected episode roles: {archive.path.name}")
    cases = [archive.json(f"runs/{role}/case.json") for role in roles]
    require(all(case == cases[0] for case in cases), "Cross-group case mismatch between episodes")
    case = cases[0]
    pair_id = safe_component(case.get("pair_id"))
    case_sha = sha_string(case.get("case_sha256"))
    require(case.get("qualification_only", False) is flag, "Case qualification scope mismatch")
    return Group(archive, flag, pair_id, case_sha, roles)


def actor_frames(archive, member):
    ids = set()
    total = 0
    # Validate the gzip's original compressed bytes before interpreting any row.
    with contextlib.closing(gzip.GzipFile(fileobj=io.BytesIO(archive.read(member)))) as stream:
        while True:
            line = stream.readline(MAX_ACTOR_LINE + 1)
            if not line:
                break
            total += len(line)
            require(total <= MAX_ACTOR_EXPANDED and len(line) <= MAX_ACTOR_LINE, "Actor stream exceeds safety limit")
            row = strict_json(line)
            require(isinstance(row, dict) and isinstance(row.get("request"), dict), "Invalid actor request")
            require("frame" in row["request"], "Actor request lacks frame field")
            frame = row["request"]["frame"]
            if frame is None:
                continue
            require(isinstance(frame, dict), "Invalid actor frame")
            number = frame.get("frame_id")
            require(type(number) is int and 0 <= number <= 999999, "Invalid actor frame_id")
            require(number not in ids, f"Duplicate actor frame_id: {number}")
            ids.add(number)
    return ids


def validate_group(group):
    archive = group.archive
    archive.authenticate()
    expected_count = 217 if group.qualification else 901
    require(REQUIRED_IDENTITY <= archive.files.keys(), "Required identity evidence missing")
    require(any(n.startswith("registration/") for n in archive.files), "Registration evidence missing")
    for role in group.roles:
        prefix = f"runs/{role}/"
        require({prefix + name for name in REQUIRED_RECORDS} <= archive.files.keys(), f"Required records missing: {role}")
        require(prefix + "failure.json" not in archive.files, f"Episode has failure.json: {role}")
        summary = archive.json(prefix + "summary.json")
        expected_variant = ("dynamic_" + role.rsplit("_repeat", 1)[0]) if group.qualification else role
        require(summary.get("status") == "completed", f"Incomplete episode: {role}")
        require(summary.get("pair_id") == group.pair_id and summary.get("case_sha256") == group.case_sha,
                f"Cross-group case/summary mismatch: {role}")
        require(summary.get("variant") == expected_variant, f"Wrong summary variant: {role}")
        require(isinstance(summary.get("counts"), dict), f"Invalid summary counts: {role}")
        require(summary["counts"].get("delivered_frames") == expected_count,
                f"Wrong delivered-frame count: {role}")
        frames = actor_frames(archive, prefix + "actor.jsonl.gz")
        require(len(frames) == expected_count, f"Wrong actor-frame count: {role}")
        group.frames[role] = frames
        group.summaries[role] = archive.files[prefix + "summary.json"]
    audit_names = set()
    for role in group.roles:
        name = role + "_audit.json" if group.qualification else group.pair_id + "_" + role.removeprefix("dynamic_") + "_audit.json"
        member = "audits/" + name
        audit_names.add(member)
        audit = archive.json(member).get("independent_uid", {})
        require(isinstance(audit, dict), f"Invalid audit identity: {member}")
        require(audit.get("episode") == role and audit.get("case") == group.pair_id,
                f"Audit case/episode mismatch: {member}")
    require({n for n in archive.files if n.startswith("audits/")} == audit_names, "Unexpected/missing audit files")
    if group.qualification:
        required = {"qualification/" + n for n in ("case.json", "baseline_40f7_exact_repeat.json", "combined_079a_exact_repeat.json", "PROGRESS.json")}
        require({n for n in archive.files if n.startswith("qualification/")} == required, "Qualification metadata mismatch")
        require(archive.json("qualification/case.json") == archive.json(f"runs/{group.roles[0]}/case.json"),
                "Qualification case differs from episode cases")
    else:
        require("identity/EXECUTION_BRIDGE.json" in archive.files, "Formal execution bridge evidence missing")
    # Validate all destinations before writing, even for otherwise opaque evidence.
    for name in archive.files:
        safe_path(group.destination(name))


def bind_pixels(group, archives):
    actual = {role: set() for role in group.roles}
    for archive in archives:
        m = archive.manifest
        if m["kind"] != "original_delivered_pngs" or m.get("paired_raw_log_archive_sha256") != group.archive.expected_sha:
            continue
        archive.authenticate()
        role = m.get("episode")
        require(role in group.roles, "Pixel archive has unexpected episode")
        require(m.get("case_sha256") == group.case_sha, f"Cross-group pixel case binding: {archive.path.name}")
        require(m.get("summary_sha256") == group.summaries[role], f"Pixel summary binding mismatch: {archive.path.name}")
        for name in archive.files:
            match = PNG_RE.fullmatch(name)
            require(match is not None, f"Unexpected pixel filename: {name}")
            number = int(match.group(1))
            require(number not in actual[role], f"Duplicate/overlapping PNG frame_id: {role}/{number}")
            actual[role].add(number)
        group.pixels.append(archive)
    for role in group.roles:
        require(actual[role] == group.frames[role],
                f"Missing/extra PNGs for {role}: expected {len(group.frames[role])}, found {len(actual[role])}; "
                f"missing={sorted(group.frames[role] - actual[role])[:10]}, extra={sorted(actual[role] - group.frames[role])[:10]}")


def copy_checked(archive, name, destination):
    """Stream every original byte, checking ZIP CRC and manifest SHA-256."""
    h = hashlib.sha256()
    count = 0
    with archive.zip.open(name) as source:
        with (open(destination, "xb") if destination is not None else contextlib.nullcontext()) as output:
            while chunk := source.read(CHUNK):
                count += len(chunk)
                require(count <= MAX_MEMBER, "Member exceeded streaming safety limit")
                h.update(chunk)
                if output is not None:
                    output.write(chunk)
    require(count == archive.zip.getinfo(name).file_size, f"ZIP member size mismatch: {name}")
    require(h.hexdigest() == archive.files[name], f"Member SHA-256 mismatch: {name}")
    return count


def require_fresh_output(output):
    require(not os.path.lexists(output), "Output already exists; choose a new directory")
    require(output.parent.is_dir(), "Output parent must already exist")
    for part in (output.parent, *output.parent.parents):
        require(not part.is_symlink(), "Output ancestor must not be a symlink")


def restore(index_paths, archive_dirs, cases=(), qualification=False, output=None, verify_only=False):
    require(cases or qualification, "Select at least one --case or --qualification")
    require(len(set(cases)) == len(cases), "Duplicate case selection")
    for case in cases:
        safe_component(case)
    require(verify_only or output is not None, "--output is required unless --verify-only")
    require(not (verify_only and output is not None), "--verify-only does not accept --output")
    if output is not None:
        output = Path(os.path.abspath(output))
        require_fresh_output(output)
    expected = read_indexes([Path(p) for p in index_paths])
    directories = [Path(p) for p in archive_dirs]
    require(all(p.is_dir() for p in directories), "Archive directory is missing")
    ignored = []
    missing = []
    with contextlib.ExitStack() as stack:
        archives = []
        for name, digest in expected.items():
            candidates = list(dict.fromkeys(p / name for p in directories if os.path.lexists(p / name)))
            require(len(candidates) <= 1, f"Ambiguous archive filename in multiple directories: {name}")
            if not candidates:
                missing.append(name)
                continue
            archive = inspect_archive(candidates[0], digest, stack)
            if archive is None:
                ignored.append({"file_name": name, "reason": "no supported dynamic-evidence manifest"})
            else:
                archives.append(archive)
        groups = [read_group(a) for a in archives if a.manifest["kind"] == "actual_raw_evidence"]
        selected = [g for g in groups if (qualification and g.qualification) or (not g.qualification and g.pair_id in cases)]
        for case in cases:
            require(sum(g.pair_id == case and not g.qualification for g in selected) == 1,
                    f"Selected case must have exactly one local raw archive: {case}")
        if qualification:
            require(sum(g.qualification for g in selected) == 1, "Qualification must have exactly one local raw archive")
        for group in selected:
            validate_group(group)
            bind_pixels(group, archives)
        plan = []
        manifests = []
        selected_names = set()
        for group in selected:
            selected_archives = [group.archive, *group.pixels]
            for archive in selected_archives:
                selected_names.add(archive.path.name)
                manifests.append((f"archived_identity/{group.label}/manifests/{archive.expected_sha}.MANIFEST.json", archive.manifest_bytes))
                for name in archive.files:
                    relative = (group.destination(name) if archive is group.archive else
                                group.episode_root(archive.manifest["episode"]) + "/" + name)
                    plan.append((archive, name, relative))
        all_paths = [p[2] for p in plan] + [m[0] for m in manifests] + ["RESTORE_REPORT.json"]
        check_path_collisions(all_paths)
        require(sum(a.zip.getinfo(n).file_size for a, n, _ in plan) <= MAX_TOTAL_EXPANDED, "Selection exceeds total safety limit")
        for archive in archives:
            if archive.path.name not in selected_names:
                ignored.append({"file_name": archive.path.name, "reason": "dynamic archive outside selected complete groups"})
        report = {
            "schema": SCHEMA, "mode": "verified_only" if verify_only else "restored_original_evidence",
            "scope": "Saved-byte integrity and complete actor-to-PNG membership only; no image decoding, native execution, model execution, rendering, or result reproduction.",
            "original_actor_image_paths": "Preserved byte-for-byte; paths describe the historical execution and are not replay destinations.",
            "archived_identity": "Historical evidence only, isolated under archived_identity; not a current-machine execution lock.",
            "archives": [{"file_name": a.path.name, "sha256": a.expected_sha} for a in archives if a.path.name in selected_names],
            "groups": [{"pair_id": g.pair_id, "qualification": g.qualification, "case_sha256": g.case_sha,
                        "episodes": [{"episode": role, "restored_relative_path": g.episode_root(role),
                                      "png_count": len(g.frames[role]), "summary_sha256": g.summaries[role]}
                                     for role in g.roles]} for g in selected],
            "ignored_local_archives": ignored,
            "indexed_archives_not_present": missing,
            "files": [{"archive": a.path.name, "member": n, "restored_relative_path": r, "sha256": a.files[n]}
                      for a, n, r in plan],
        }
        staging = None
        try:
            if not verify_only:
                staging = Path(tempfile.mkdtemp(prefix=".dynamic-evidence-restore-", dir=output.parent))
            verified_bytes = 0
            for archive, name, relative in plan:
                target = staging / relative if staging is not None else None
                if target is not None:
                    target.parent.mkdir(parents=True, exist_ok=True)
                verified_bytes += copy_checked(archive, name, target)
            report["verified_original_file_count"] = len(plan)
            report["verified_original_bytes"] = verified_bytes
            report["verified_input_png_count"] = sum(len(ids) for g in selected for ids in g.frames.values())
            if staging is not None:
                for relative, data in manifests:
                    target = staging / relative
                    target.parent.mkdir(parents=True, exist_ok=True)
                    target.write_bytes(data)
                (staging / "RESTORE_REPORT.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
                # mkdir is exclusive: unlike rename, it never replaces a raced-in empty directory.
                require_fresh_output(output)
                output.mkdir()
                try:
                    for child in staging.iterdir():
                        child.rename(output / child.name)
                except BaseException:
                    shutil.rmtree(output)
                    raise
            return report
        finally:
            if staging is not None:
                shutil.rmtree(staging, ignore_errors=True)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--index", type=Path, action="append", required=True, help="External filename/SHA-256 index; repeatable")
    p.add_argument("--archives", type=Path, nargs="+", action="extend", required=True, help="Local ZIP directory or directories; no download")
    p.add_argument("--case", action="append", default=[], help="Exact pair_id stored in both case.json files; repeatable")
    p.add_argument("--qualification", action="store_true", help="Also select the complete four-repeat native qualification archive group")
    p.add_argument("--output", type=Path, help="New output directory under an existing nonsymlink parent")
    p.add_argument("--verify-only", action="store_true", help="Read/check every selected original byte without copying files")
    args = p.parse_args(argv)
    try:
        report = restore(args.index, args.archives, args.case, args.qualification, args.output, args.verify_only)
    except (RestoreError, OSError, zipfile.BadZipFile, EOFError, RuntimeError, ValueError, KeyError, TypeError, zlib.error) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    print(json.dumps({k: v for k, v in report.items() if k != "files"}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
