"""Offline tests. Synthetic PNG bytes are intentionally not decoded by the restorer."""
import copy
import gzip
import hashlib
import json
from pathlib import Path
import stat
import struct
import tempfile
import unittest
import warnings
import zipfile

import restore_dynamic_evidence as r


def encoded(value):
    return (json.dumps(value, sort_keys=True) + "\n").encode()


def sha(data):
    return hashlib.sha256(data).hexdigest()


class Fixture:
    def __init__(self, root, native=False):
        self.root = root
        self.native = native
        self.roles = r.NATIVE_ROLES if native else r.FORMAL_ROLES
        self.count = 217 if native else 901
        self.case = {"pair_id": "synthetic_native" if native else "synthetic_pair",
                     "case_sha256": "a" * 64, "qualification_only": native}
        self.raw = {}
        for role in self.roles:
            prefix = f"runs/{role}/"
            for name in r.REQUIRED_RECORDS:
                self.raw[prefix + name] = b"original opaque record\n"
            self.raw[prefix + "case.json"] = encoded(self.case)
            variant = "dynamic_" + role.rsplit("_repeat", 1)[0] if native else role
            summary = {"pair_id": self.case["pair_id"], "case_sha256": self.case["case_sha256"],
                       "variant": variant, "status": "completed", "counts": {"delivered_frames": self.count}}
            self.raw[prefix + "summary.json"] = encoded(summary)
            rows = [{"request": {"frame": {"frame_id": i * 2, "image": {"path": "historical/current_source_input.bgr"}}}}
                    for i in range(self.count)]
            rows.insert(1, {"request": {"frame": None}})
            self.raw[prefix + "actor.jsonl.gz"] = gzip.compress(b"".join(encoded(row) for row in rows), mtime=0)
            audit_name = role + "_audit.json" if native else self.case["pair_id"] + "_" + role.removeprefix("dynamic_") + "_audit.json"
            self.raw["audits/" + audit_name] = encoded({"independent_uid": {"episode": role, "case": self.case["pair_id"]}})
        for name in r.REQUIRED_IDENTITY:
            self.raw[name] = encoded({"historical": True})
        self.raw["registration/PLAN.json"] = encoded({"historical": True})
        if native:
            self.raw["qualification/case.json"] = encoded(self.case)
            for name in ("baseline_40f7_exact_repeat.json", "combined_079a_exact_repeat.json", "PROGRESS.json"):
                self.raw["qualification/" + name] = encoded({})
        else:
            self.raw["identity/EXECUTION_BRIDGE.json"] = encoded({})
        self.raw_extra = []
        self.raw_manifest_mutator = None
        self.pixel_mutator = None
        self.pixel_meta_mutator = None
        self.pixel_entries = {}
        self.index_extra = []

    @staticmethod
    def write_zip(path, files, manifest, extra=()):
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", UserWarning)
            with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
                for name, data in files.items():
                    z.writestr(name, data)
                for name, data in extra:
                    z.writestr(name, data)
                z.writestr("MANIFEST.json", encoded(manifest))
        return {"file_name": path.name, "sha256": r.sha_file(path)}

    def build(self):
        manifest = {"kind": "actual_raw_evidence", "native_qualification_only": self.native,
                    "files": {name: sha(data) for name, data in self.raw.items()}}
        if self.raw_manifest_mutator:
            self.raw_manifest_mutator(manifest)
        rows = [self.write_zip(self.root / "logs.zip", self.raw, manifest, self.raw_extra)]
        for n, role in enumerate(self.roles):
            files = {f"input_frames/{i * 2:06d}.png": b"synthetic encoded image " + str(i).encode() for i in range(self.count)}
            if self.pixel_mutator:
                self.pixel_mutator(n, files)
            self.pixel_entries[n] = files
            meta = {"kind": "original_delivered_pngs", "episode": role,
                    "case_sha256": self.case["case_sha256"], "summary_sha256": sha(self.raw[f"runs/{role}/summary.json"]),
                    "paired_raw_log_archive_sha256": rows[0]["sha256"], "files": {name: sha(data) for name, data in files.items()}}
            if self.pixel_meta_mutator:
                self.pixel_meta_mutator(n, meta)
            rows.append(self.write_zip(self.root / f"pixels-{n}.zip", files, meta))
        self.rows = rows + self.index_extra
        self.index = self.root / "EVIDENCE_ARCHIVES.json"
        self.index.write_bytes(encoded({"access": "local offline test", "archives": self.rows}))
        return self

    def run(self, output=None, verify=True):
        return r.restore([self.index], [self.root], [] if self.native else [self.case["pair_id"]],
                         self.native, output=output, verify_only=verify)


class RestoreTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def assert_rejected(self, fixture, message=None):
        fixture.build()
        output = self.root / "out"
        with self.assertRaises((r.RestoreError, zipfile.BadZipFile, OSError)) as caught:
            fixture.run(output=output, verify=False)
        if message:
            self.assertIn(message, str(caught.exception))
        self.assertFalse(output.exists())
        self.assertFalse(list(self.root.glob(".dynamic-evidence-restore-*")))

    def test_formal_sparse_numbering_and_byte_exact_restore(self):
        f = Fixture(self.root).build()
        report = f.run(output=self.root / "out", verify=False)
        self.assertEqual(report["verified_input_png_count"], 1802)
        self.assertTrue((self.root / "out/RESTORE_REPORT.json").is_file())
        for item in report["files"]:
            with zipfile.ZipFile(self.root / item["archive"]) as z:
                self.assertEqual((self.root / "out" / item["restored_relative_path"]).read_bytes(), z.read(item["member"]))
        self.assertFalse((self.root / "out/runtime/registration/EXECUTION_LOCK.json").exists())
        actor = self.root / "out/formal_results/runs/synthetic_pair/dynamic_baseline_40f7/actor.jsonl.gz"
        self.assertIn(b"historical/current_source_input.bgr", gzip.decompress(actor.read_bytes()))

    def test_native_four_repeats_restore(self):
        f = Fixture(self.root, native=True).build()
        report = f.run(output=self.root / "out", verify=False)
        self.assertEqual(report["verified_input_png_count"], 868)
        for role in r.NATIVE_ROLES:
            self.assertEqual(len(list((self.root / "out/native_qualification" / role / "input_frames").glob("*.png"))), 217)
        self.assertEqual((self.root / "out/native_qualification/case.json").read_bytes(), encoded(f.case))

    def test_verify_only_leaves_no_output(self):
        f = Fixture(self.root).build()
        before = set(self.root.iterdir())
        report = f.run()
        self.assertEqual(set(self.root.iterdir()), before)
        self.assertEqual(report["mode"], "verified_only")
        self.assertEqual(report["verified_input_png_count"], 1802)

    def test_arbitrary_zip_filenames_supported(self):
        f = Fixture(self.root).build()
        for i, row in enumerate(f.rows):
            (self.root / row["file_name"]).rename(self.root / f"random-{i}.zip")
            row["file_name"] = f"random-{i}.zip"
        f.index.write_bytes(encoded({"archives": f.rows}))
        self.assertEqual(f.run()["verified_input_png_count"], 1802)

    def test_old_source_and_unavailable_other_groups_ignored(self):
        f = Fixture(self.root)
        with zipfile.ZipFile(self.root / "old-source.zip", "w") as z:
            z.writestr("code.py", b"raise RuntimeError('never execute')")
        f.index_extra = [{"file_name": "old-source.zip", "sha256": r.sha_file(self.root / "old-source.zip")},
                         {"file_name": "other-not-downloaded.zip", "sha256": "f" * 64}]
        f.build()
        report = f.run()
        self.assertEqual(report["ignored_local_archives"][0]["file_name"], "old-source.zip")
        self.assertEqual(report["indexed_archives_not_present"], ["other-not-downloaded.zip"])

    def test_chinese_old_source_zips_in_public_index(self):
        f = Fixture(self.root)
        names = ("自瞄40毫秒对齐首配对_完整源码原始日志_29发15有效.zip",
                 "新源码079a7fe首例回归_完整源码与事件_首杀35发15有效.zip")
        for name in names:
            with zipfile.ZipFile(self.root / name, "w") as z:
                z.writestr("说明/旧源码.py", b"raise RuntimeError('must not execute')")
            f.index_extra.append({"file_name": name, "sha256": r.sha_file(self.root / name)})
        f.build()
        report = f.run(output=self.root / "out", verify=False)
        self.assertEqual(report["verified_input_png_count"], 1802)
        self.assertEqual({a["file_name"] for a in report["ignored_local_archives"]}, set(names))
        self.assertFalse((self.root / "out/说明").exists())

    def test_chinese_selected_archive_names(self):
        f = Fixture(self.root).build()
        for i, row in enumerate(f.rows):
            new_name = f"原始动态证据 {i}.zip"
            (self.root / row["file_name"]).rename(self.root / new_name)
            row["file_name"] = new_name
        f.index.write_bytes(encoded({"archives": f.rows}))
        report = f.run(output=self.root / "out", verify=False)
        self.assertEqual(report["verified_input_png_count"], 1802)
        for row in f.rows:
            manifest = self.root / "out/archived_identity/synthetic_pair/manifests" / (row["sha256"] + ".MANIFEST.json")
            self.assertTrue(manifest.is_file())

    def test_unicode_index_basename_security_and_collisions(self):
        for name in ("../源码.zip", "/源码.zip", "目录/源码.zip", "目录\\源码.zip", "C:源码.zip",
                     "源码\x00.zip", "源码\u202e.zip", "CON.zip", "源码.zip ", "源码?.zip"):
            with self.subTest(name=repr(name)), self.assertRaises(r.RestoreError):
                r.safe_archive_basename(name)
        with self.assertRaisesRegex(r.RestoreError, "overlapping"):
            r.check_archive_name_collisions(["café.zip", "cafe\u0301.zip"])
        with self.assertRaisesRegex(r.RestoreError, "overlapping"):
            r.check_archive_name_collisions(["源A.zip", "源a.zip"])
        # Unicode support is deliberately limited to outer archive basenames.
        with self.assertRaises(r.RestoreError):
            r.safe_path("identity/源码.json")

    def test_legacy_index_ignores_local_path(self):
        f = Fixture(self.root).build()
        f.index.write_bytes(encoded([{"filename": row["file_name"], "sha256": row["sha256"],
                                     "local_path": "ignored/nonexistent.zip"} for row in f.rows]))
        self.assertEqual(f.run()["verified_input_png_count"], 1802)

    def test_path_traversal_absolute_windows_reserved_and_overlap(self):
        for name in ("../escape", "/absolute", "C:/outside", "identity/../escape", "identity//empty",
                     "identity/back\\slash", "identity/CON.txt", "identity/dot.", "identity/file/x"):
            with self.subTest(name=name):
                f = Fixture(self.root)
                f.raw[name] = b"bad"
                if name == "identity/file/x":
                    f.raw["identity/file"] = b"overlapping"
                self.assert_rejected(f)

    def test_casefold_collision(self):
        f = Fixture(self.root)
        f.raw["identity/case.json"] = b"a"
        f.raw["identity/CASE.json"] = b"b"
        self.assert_rejected(f, "overlapping")

    def test_duplicate_entry(self):
        f = Fixture(self.root)
        f.raw_extra = [("identity/SOURCE_SNAPSHOT.json", b"duplicate")]
        self.assert_rejected(f, "Duplicate")

    def test_undeclared_entry(self):
        f = Fixture(self.root)
        f.raw_extra = [("identity/undeclared.json", b"extra")]
        self.assert_rejected(f, "Undeclared")

    def test_missing_declared_entry(self):
        f = Fixture(self.root)
        f.raw_manifest_mutator = lambda m: m["files"].update({"identity/absent.json": "0" * 64})
        self.assert_rejected(f, "missing")

    def test_symlink_entry(self):
        f = Fixture(self.root)
        link = zipfile.ZipInfo("identity/link")
        link.create_system = 3
        link.external_attr = (stat.S_IFLNK | 0o777) << 16
        f.raw_extra = [(link, b"target")]
        f.raw_manifest_mutator = lambda m: m["files"].update({"identity/link": sha(b"target")})
        self.assert_rejected(f, "symlink")

    def test_zip_hash_mismatch(self):
        f = Fixture(self.root).build()
        f.rows[0]["sha256"] = "0" * 64
        f.index.write_bytes(encoded({"archives": f.rows}))
        with self.assertRaisesRegex(r.RestoreError, "ZIP SHA"):
            f.run()

    def test_member_hash_mismatch_cleans_staging(self):
        f = Fixture(self.root)
        f.raw_manifest_mutator = lambda m: m["files"].update({"identity/SOURCE_SNAPSHOT.json": "0" * 64})
        self.assert_rejected(f, "Member SHA")

    def test_broken_zip(self):
        f = Fixture(self.root).build()
        (self.root / "logs.zip").write_bytes(b"not a zip")
        with self.assertRaises(zipfile.BadZipFile):
            f.run()

    def test_physically_overlapping_zip_entries(self):
        f = Fixture(self.root).build()
        archive = self.root / "pixels-0.zip"
        data = bytearray(archive.read_bytes())
        start = data.find(b"PK\x01\x02")
        self.assertGreaterEqual(start, 0)
        name_length, extra_length, comment_length = struct.unpack_from("<HHH", data, start + 28)
        second = start + 46 + name_length + extra_length + comment_length
        self.assertEqual(data[second:second + 4], b"PK\x01\x02")
        # Two different central-directory members now claim the same local bytes.
        struct.pack_into("<I", data, second + 42, struct.unpack_from("<I", data, start + 42)[0])
        archive.write_bytes(data)
        f.rows[1]["sha256"] = r.sha_file(archive)
        f.index.write_bytes(encoded({"archives": f.rows}))
        output = self.root / "out"
        with self.assertRaises(zipfile.BadZipFile):
            f.run(output=output, verify=False)
        self.assertFalse(output.exists())
        self.assertFalse(list(self.root.glob(".dynamic-evidence-restore-*")))

    def test_existing_output_even_empty(self):
        f = Fixture(self.root).build()
        out = self.root / "out"
        out.mkdir()
        with self.assertRaisesRegex(r.RestoreError, "already exists"):
            f.run(output=out, verify=False)
        self.assertTrue(out.is_dir())

    def test_dangling_output_symlink(self):
        f = Fixture(self.root).build()
        out = self.root / "out"
        out.symlink_to(self.root / "absent")
        with self.assertRaisesRegex(r.RestoreError, "already exists"):
            f.run(output=out, verify=False)

    def test_symlink_output_ancestor(self):
        f = Fixture(self.root).build()
        (self.root / "real").mkdir()
        (self.root / "link").symlink_to(self.root / "real", target_is_directory=True)
        with self.assertRaisesRegex(r.RestoreError, "ancestor"):
            f.run(output=self.root / "link/out", verify=False)

    def test_case_cross_binding(self):
        f = Fixture(self.root)
        bad = dict(f.case, pair_id="other_pair")
        f.raw[f"runs/{f.roles[1]}/case.json"] = encoded(bad)
        self.assert_rejected(f, "case mismatch")

    def test_summary_cross_binding(self):
        f = Fixture(self.root)
        n = f"runs/{f.roles[0]}/summary.json"
        d = json.loads(f.raw[n]); d["case_sha256"] = "b" * 64; f.raw[n] = encoded(d)
        self.assert_rejected(f, "case/summary")

    def test_png_case_summary_and_log_bindings(self):
        for field in ("case_sha256", "summary_sha256", "paired_raw_log_archive_sha256"):
            with self.subTest(field=field):
                f = Fixture(self.root)
                f.pixel_meta_mutator = lambda n, m: m.update({field: "b" * 64}) if n == 0 else None
                self.assert_rejected(f)

    def test_missing_extra_wrong_name_png(self):
        for kind in ("missing", "extra", "invalid_name"):
            with self.subTest(kind=kind):
                f = Fixture(self.root)
                def mutate(n, files):
                    if n:
                        return
                    if kind == "missing":
                        files.pop("input_frames/000000.png")
                    elif kind == "extra":
                        files["input_frames/999998.png"] = b"extra"
                    else:
                        files["input_frames/0.png"] = files.pop("input_frames/000000.png")
                f.pixel_mutator = mutate
                self.assert_rejected(f)

    def test_duplicate_png_across_parts(self):
        f = Fixture(self.root).build()
        duplicate = self.root / "pixels-duplicate.zip"
        duplicate.write_bytes((self.root / "pixels-0.zip").read_bytes())
        f.rows.append({"file_name": duplicate.name, "sha256": r.sha_file(duplicate)})
        f.index.write_bytes(encoded({"archives": f.rows}))
        with self.assertRaisesRegex(r.RestoreError, "Duplicate/overlapping PNG"):
            f.run()

    def test_actor_duplicate_frame_id(self):
        f = Fixture(self.root)
        n = f"runs/{f.roles[0]}/actor.jsonl.gz"
        rows = gzip.decompress(f.raw[n]).splitlines(); rows.append(rows[0]); f.raw[n] = gzip.compress(b"\n".join(rows), mtime=0)
        self.assert_rejected(f, "Duplicate actor")

    def test_actor_png_set_mismatch_same_count(self):
        f = Fixture(self.root)
        n = f"runs/{f.roles[0]}/actor.jsonl.gz"
        rows = [json.loads(row) for row in gzip.decompress(f.raw[n]).splitlines()]
        rows[0]["request"]["frame"]["frame_id"] = 999999
        f.raw[n] = gzip.compress(b"".join(encoded(row) for row in rows), mtime=0)
        self.assert_rejected(f, "Missing/extra PNGs")

    def test_wrong_fixed_frame_count(self):
        f = Fixture(self.root)
        n = f"runs/{f.roles[0]}/summary.json"
        d = json.loads(f.raw[n]); d["counts"]["delivered_frames"] = 900; f.raw[n] = encoded(d)
        self.assert_rejected(f, "delivered-frame count")

    def test_duplicate_index_filename_or_json_key(self):
        f = Fixture(self.root).build()
        f.index.write_bytes(encoded({"archives": [*f.rows, f.rows[0]]}))
        with self.assertRaisesRegex(r.RestoreError, "Duplicate index"):
            f.run()
        f.index.write_bytes(b'{"archives": [], "archives": []}')
        with self.assertRaisesRegex(r.RestoreError, "Duplicate JSON"):
            f.run()

    def test_missing_selected_pixel_archive(self):
        f = Fixture(self.root).build()
        (self.root / "pixels-0.zip").unlink()
        with self.assertRaisesRegex(r.RestoreError, "Missing/extra PNG"):
            f.run()

    def test_ambiguous_filename_across_directories(self):
        f = Fixture(self.root).build()
        other = self.root / "other"
        other.mkdir()
        (other / "logs.zip").write_bytes((self.root / "logs.zip").read_bytes())
        with self.assertRaisesRegex(r.RestoreError, "Ambiguous"):
            r.restore([f.index], [self.root, other], [f.case["pair_id"]], verify_only=True)

    def test_symlink_archive(self):
        f = Fixture(self.root).build()
        (self.root / "logs.zip").rename(self.root / "log-real.zip")
        (self.root / "logs.zip").symlink_to(self.root / "log-real.zip")
        with self.assertRaisesRegex(r.RestoreError, "regular file"):
            f.run()


if __name__ == "__main__":
    unittest.main(verbosity=2)
