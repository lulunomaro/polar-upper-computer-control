#!/usr/bin/env python3
"""Read-only, stdlib cross-host log diagnostic with exact discrete semantics.

Exit 0: exact functional logs or float-only drift within declared tolerances.
Exit 1: a strict difference (including pixels) or out-of-tolerance float.
Exit 2: invalid/missing input or an existing output; no replacement is made.
Neither exit 0 nor a tolerance match claims equivalent performance.
"""
from __future__ import annotations

import argparse
from collections import Counter
import gzip
import hashlib
from itertools import zip_longest
import json
import math
from pathlib import Path
import sys

VERSION = "portable-rmcs-cross-host-strict-v1"
LINE_FILES = ("actor.jsonl.gz", "environment.jsonl.gz")
EVENT_FILES = tuple(name + ".json.gz" for name in (
    "launches", "resolutions", "contacts", "referee_events",
    "fire_transport", "fire_attempts"))
IGNORED_KEYS = frozenset(("path", "wall_seconds", "wall_time_s"))
HARD_KINDS = frozenset(("type_difference", "missing_field", "length_difference",
    "integer_difference", "boolean_difference", "uid_difference",
    "categorical_difference", "pixel_hash_difference", "float_outside_tolerance"))


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def reject_constant(value):
    raise ValueError("Non-finite JSON number: " + value)


def finite_float(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("Non-finite JSON number: " + value)
    return number


def parse_json(text):
    return json.loads(text, parse_constant=reject_constant, parse_float=finite_float)


def read_json(path):
    return parse_json(Path(path).read_text())


class Diagnostic:
    def __init__(self, atol, rtol, example_limit=40):
        if not all(math.isfinite(x) and x >= 0 for x in (atol, rtol)):
            raise ValueError("Tolerances must be finite and nonnegative")
        self.atol, self.rtol = atol, rtol
        self.counts = Counter()
        self.examples = []
        self.example_limit = example_limit
        self.max_float_delta = 0.0
        self.pixel_total = 0

    def difference(self, kind, path, left=None, right=None):
        self.counts[kind] += 1
        if len(self.examples) < self.example_limit:
            self.examples.append(dict(kind=kind, path=path, left=left, right=right))

    def walk(self, a, b, path, key="", pixel=False):
        if key in IGNORED_KEYS:
            return
        if pixel:
            self.pixel_total += 1
            if type(a) is not type(b) or a != b:
                self.difference("pixel_hash_difference", path, a, b)
            return
        if type(a) is not type(b):
            self.difference("type_difference", path,
                            {"type": type(a).__name__, "value": a},
                            {"type": type(b).__name__, "value": b})
            return
        if isinstance(a, dict):
            for child in sorted(a.keys() | b.keys()):
                if child in IGNORED_KEYS:
                    continue
                child_path = path + "." + child
                if child not in a or child not in b:
                    self.difference("missing_field", child_path,
                                    child in a, child in b)
                else:
                    self.walk(a[child], b[child], child_path, child,
                              pixel=(key == "image" and child == "sha256"))
            return
        if isinstance(a, list):
            if len(a) != len(b):
                self.difference("length_difference", path, len(a), len(b))
            for index, (left, right) in enumerate(zip(a, b)):
                self.walk(left, right, f"{path}[{index}]", key=key)
            return
        # UIDs are exact even if a future log encodes them numerically.
        if key == "uid" or key.endswith("_uid"):
            if a != b:
                self.difference("uid_difference", path, a, b)
        elif isinstance(a, bool):
            if a != b:
                self.difference("boolean_difference", path, a, b)
        elif isinstance(a, int):
            if a != b:
                self.difference("integer_difference", path, a, b)
        elif isinstance(a, float):
            if not math.isfinite(a) or not math.isfinite(b):
                raise ValueError("Non-finite float at " + path)
            if a != b:
                delta = abs(a - b)
                if not math.isfinite(delta):
                    raise ValueError("Float difference overflows at " + path)
                self.max_float_delta = max(self.max_float_delta, delta)
                kind = ("float_within_tolerance" if math.isclose(
                    a, b, abs_tol=self.atol, rel_tol=self.rtol)
                    else "float_outside_tolerance")
                self.difference(kind, path, a, b)
        elif a != b:
            self.difference("categorical_difference", path, a, b)


def compare(left, right, atol=1e-8, rtol=1e-7):
    left, right = Path(left).resolve(), Path(right).resolve()
    diagnostic = Diagnostic(atol, rtol)
    summaries = [read_json(root / "summary.json") for root in (left, right)]
    for key in ("case_sha256", "variant", "protocol_id"):
        if key not in summaries[0] or key not in summaries[1]:
            raise ValueError("Missing summary identity: " + key)
        if summaries[0][key] != summaries[1][key]:
            raise ValueError("Different " + key + "; not same-source same-case repeats")
    if any(s.get("status") != "completed" for s in summaries):
        raise ValueError("Completed episodes required; retain failures separately")

    names = ("summary.json",) + LINE_FILES + EVENT_FILES
    input_hashes = {
        side: {name: sha256(root / name) for name in names}
        for side, root in (("left", left), ("right", right))}
    records = {}
    sentinel = object()
    for name in LINE_FILES:
        count_left = count_right = 0
        with gzip.open(left / name, "rt") as ls, gzip.open(right / name, "rt") as rs:
            for index, (lraw, rraw) in enumerate(zip_longest(ls, rs, fillvalue=sentinel)):
                count_left += lraw is not sentinel
                count_right += rraw is not sentinel
                if lraw is sentinel or rraw is sentinel:
                    # Parse the remaining record too, failing closed on malformed JSON.
                    parse_json(rraw if lraw is sentinel else lraw)
                    continue
                diagnostic.walk(parse_json(lraw), parse_json(rraw), f"{name}[{index}]")
        if count_left != count_right:
            diagnostic.difference("length_difference", name, count_left, count_right)
        records[name] = [count_left, count_right]
    for name in EVENT_FILES:
        with gzip.open(left / name, "rt") as ls, gzip.open(right / name, "rt") as rs:
            a, b = parse_json(ls.read()), parse_json(rs.read())
        if not isinstance(a, list) or not isinstance(b, list):
            raise ValueError("Expected event arrays: " + name)
        records[name] = [len(a), len(b)]
        diagnostic.walk(a, b, name)
    # Compare reported outcomes too; float tolerances remain diagnostics only.
    for key in ("counts", "windows", "first_kill"):
        if key not in summaries[0] or key not in summaries[1]:
            raise ValueError("Missing summary outcome: " + key)
        diagnostic.walk(summaries[0][key], summaries[1][key], "summary.json." + key, key)
    for side, root in (("left", left), ("right", right)):
        if any(sha256(root / name) != digest for name, digest in input_hashes[side].items()):
            raise ValueError("Input changed during comparison: " + side)

    hard = sum(diagnostic.counts[key] for key in HARD_KINDS)
    exact = not diagnostic.counts
    classification = ("exact_functional_match" if exact else
                      "strict_differences" if hard else "float_drift_only")
    return {
        "schema": VERSION, "comparator_sha256": sha256(__file__),
        "left": str(left), "right": str(right), "classification": classification,
        "exact_functional_match": exact, "strict_difference_count": hard,
        "performance_equivalence_claimed": False,
        "tolerances_for_float_values_only": {"absolute": atol, "relative": rtol},
        "counts": dict(diagnostic.counts), "examples": diagnostic.examples,
        "examples_truncated": sum(diagnostic.counts.values()) > len(diagnostic.examples),
        "largest_absolute_float_difference": diagnostic.max_float_delta,
        "compared_pixel_hashes": diagnostic.pixel_total,
        "changed_pixel_hashes": diagnostic.counts["pixel_hash_difference"],
        "compared_record_counts": records, "input_file_sha256": input_hashes,
        "case_sha256": summaries[0]["case_sha256"], "variant": summaries[0]["variant"],
        "left_source_assets": summaries[0].get("asset_hashes"),
        "right_source_assets": summaries[1].get("asset_hashes"),
        "left_result": summaries[0]["windows"], "right_result": summaries[1]["windows"],
        "left_first_kill": summaries[0]["first_kill"],
        "right_first_kill": summaries[1]["first_kill"],
        "excluded_keys": sorted(IGNORED_KEYS),
        "interpretation": "Integers, booleans, types, UIDs, event order, and pixels are exact. "
            "Only float drift receives numeric tolerance, and all nonzero float differences "
            "are reported. Artifact-local path and wall-clock cost fields are excluded. "
            "This is a saved-log diagnostic, not a new model run, hardware qualification, "
            "or evidence of equal performance. Retain every registered seed and failure."
    }


def write_report(path, report):
    # Exclusive creation also prevents a race from silently replacing evidence.
    with Path(path).open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("left", type=Path)
    parser.add_argument("right", type=Path)
    parser.add_argument("--atol", type=float, default=1e-8)
    parser.add_argument("--rtol", type=float, default=1e-7)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        if args.out.exists() or args.out.is_symlink():
            raise ValueError("Refuse to overwrite comparison evidence")
        report = compare(args.left, args.right, args.atol, args.rtol)
        write_report(args.out, report)
        print(json.dumps({key: report[key] for key in (
            "schema", "classification", "counts", "strict_difference_count")}))
        return 1 if report["strict_difference_count"] else 0
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
