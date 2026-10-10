#!/usr/bin/env python3
"""Read-only CSV evidence audit; never grants deployment or training acceptance."""
import argparse
from collections import Counter
import csv
from decimal import Decimal, InvalidOperation
from fractions import Fraction
import hashlib
import io
import json
from pathlib import Path
import re

STAMP_COLUMNS = ("bag_ns", "ros_stamp_ns")
BOOL_COLUMNS = ("output_enabled", "output_active", "out_active", "valid", "tracking", "take_over")
ENUM_COLUMNS = ("fire", "mode", "aim_mode")


def parse_stamp(raw):
    text = (raw or "").strip()
    if not text:
        return None, "missing", False
    try:
        value = Decimal(text)
    except InvalidOperation:
        return None, "invalid", False
    if not value.is_finite():
        return None, "nonfinite", False
    if not re.fullmatch(r"[+]?[0-9]+", text) or value <= 0:
        return None, "invalid", True
    return int(text), "valid", True


def timestamp_summary(rows, column):
    counts = Counter(valid=0, invalid=0, missing=0, nonfinite=0, finite=0)
    seen = set()
    previous_valid = previous_row = first = last = None
    deltas = []
    duplicates = nonmonotonic = adjacent_equal = 0
    for row in rows:
        value, status, finite = parse_stamp(row.get(column))
        counts[status] += 1
        counts["finite"] += int(finite)
        if value is not None:
            if first is None:
                first = value
            last = value
            duplicates += int(value in seen)
            seen.add(value)
            if previous_valid is not None:
                nonmonotonic += int(value < previous_valid)
            if previous_row is not None:
                delta = value - previous_row
                adjacent_equal += int(delta == 0)
                if delta > 0:
                    deltas.append(delta)
            previous_valid = value
        previous_row = value  # Never bridge an invalid/missing row for sampling.
    median = None
    if deltas:
        ordered = sorted(deltas)
        mid = len(ordered) // 2
        median = Fraction(ordered[mid]) if len(ordered) % 2 else Fraction(ordered[mid-1] + ordered[mid], 2)
    clean = (counts["valid"] == len(rows) and not duplicates and not nonmonotonic and len(rows) > 1)
    span = last - first if first is not None and last is not None else None
    return {
        **counts, "duplicate_values": duplicates, "adjacent_equal": adjacent_equal,
        "nonmonotonic_transitions_between_valid_rows": nonmonotonic,
        "first_ns": first, "last_ns": last, "first_to_last_ns": span,
        "positive_adjacent_delta_count": len(deltas),
        "min_positive_delta_ns": min(deltas) if deltas else None,
        "max_positive_delta_ns": max(deltas) if deltas else None,
        "median_positive_delta_ns": ({"numerator": median.numerator, "denominator": median.denominator} if median is not None else None),
        "mean_rate_hz": (float(Fraction((len(rows)-1)*10**9, span)) if clean and span > 0 else None),
        "rate_scope": "all rows only when strictly increasing, unique and valid; otherwise unavailable",
    }


def boolean_value(raw):
    value = (raw or "").strip().lower()
    if value in ("0", "false"):
        return False
    if value in ("1", "true"):
        return True
    return None


def flag_summary(rows, column):
    values = Counter((row.get(column) or "").strip() for row in rows)
    result = {"raw_counts": dict(sorted(values.items()))}
    if column in BOOL_COLUMNS:
        result.update(true=0, false=0, missing=0, unknown=0)
        for raw, count in values.items():
            parsed = boolean_value(raw)
            result["missing" if not raw else "unknown" if parsed is None else "true" if parsed else "false"] += count
    else:
        result["interpretation"] = "uninterpreted enum; no truth conversion or physical-event inference"
    return result


def audit_csv(path, time_basis, required_columns=(), units=None, source_claim=None):
    """Audit one independent stream. Source and unit claims are not verified."""
    if time_basis not in STAMP_COLUMNS:
        raise ValueError("Explicit bag_ns or ros_stamp_ns time basis required")
    data = Path(path).read_bytes()
    reader = csv.reader(io.StringIO(data.decode("utf-8-sig")), strict=True)
    columns = next(reader, [])
    rows = []
    for values in reader:
        # Preserve empty records as missing rows; do not bridge them in timing.
        row = {column: values[i] if i < len(values) else None
               for i, column in enumerate(columns)}
        if len(values) > len(columns):
            row[None] = values[len(columns):]
        rows.append(row)
    violations = []
    def issue(code, detail):
        violations.append({"code": code, "detail": detail})
    missing = sorted((set(required_columns) | {time_basis}) - set(columns))
    if missing:
        issue("missing_columns", missing)
    if len(columns) != len(set(columns)):
        issue("duplicate_column_names", "Duplicate names can overwrite CSV values")
    if not rows:
        issue("empty_stream", "No data rows")
    malformed = sum(None in row or any(value is None for value in row.values()) for row in rows)
    if malformed:
        issue("row_width_mismatch", malformed)
    timestamps = {col: timestamp_summary(rows, col) for col in STAMP_COLUMNS if col in columns}
    for col, summary in timestamps.items():
        if summary["valid"] != len(rows) or summary["duplicate_values"] or summary["nonmonotonic_transitions_between_valid_rows"]:
            issue("timestamp_integrity", {"column": col, "counts": summary})
    flags = {col: flag_summary(rows, col) for col in BOOL_COLUMNS + ENUM_COLUMNS if col in columns}
    for col in BOOL_COLUMNS:
        if col in flags and (flags[col]["unknown"] or flags[col]["missing"]):
            issue("unknown_boolean_flag", col)
    units = dict(units or {})
    unknown_units = [col for col in columns if col not in STAMP_COLUMNS + BOOL_COLUMNS + ENUM_COLUMNS and not units.get(col)]
    if unknown_units:
        issue("undeclared_units", unknown_units)
    absent_unit_columns = sorted(set(units) - set(columns))
    if absent_unit_columns:
        issue("unit_claim_for_absent_column", absent_unit_columns)
    disabled_segments = []
    start = None
    for i, row in enumerate(rows + [{}]):
        disabled = i < len(rows) and any(col in columns and boolean_value(row.get(col)) is False for col in ("output_enabled", "output_active", "out_active"))
        if disabled and start is None:
            start = i + 1
        if not disabled and start is not None:
            disabled_segments.append({"first_data_row": start, "last_data_row": i, "rows": i-start+1})
            start = None
    if disabled_segments:
        issue("output_disabled_evidence", "Flag-disabled segments are unsuitable as evidence of closed-loop actuation")
    numeric = {}
    for col in columns:
        if col in STAMP_COLUMNS + BOOL_COLUMNS + ENUM_COLUMNS:
            continue
        counts = Counter(finite=0, nonfinite=0, nonnumeric=0, missing=0)
        for row in rows:
            raw = (row.get(col) or "").strip()
            if not raw:
                counts["missing"] += 1
                continue
            try:
                counts["finite" if Decimal(raw).is_finite() else "nonfinite"] += 1
            except InvalidOperation:
                counts["nonnumeric"] += 1
        numeric[col] = dict(counts)
        if counts["nonfinite"] or counts["missing"]:
            issue("incomplete_or_nonfinite_column", col)
        if units.get(col) and counts["nonnumeric"]:
            issue("nonnumeric_declared_unit_column", col)
    return {
        "provenance": {"local_path": str(path), "sha256": hashlib.sha256(data).hexdigest(), "bytes": len(data), "source_claim": source_claim, "source_claim_verified": False},
        "schema": {"columns": columns, "missing_required_columns": missing, "declared_units_unverified": units, "unknown_units": unknown_units, "malformed_rows": malformed},
        "rows": len(rows), "selected_time_basis": time_basis,
        "time_basis_note": "Each timestamp column audited independently; no clock mapping, alignment or capture-time claim",
        "timestamps": timestamps, "flags": flags, "numeric_content_counts": numeric,
        "output_disabled_segments": disabled_segments,
        "readiness": {"status": "not_established", "accepted_for_rl_or_deployment": False, "reason": "CSV integrity alone cannot establish provenance, semantics, diagnostics coverage, closed-loop actuation or deployment safety"},
        "violations": violations,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path)
    parser.add_argument("--time-basis", required=True, choices=STAMP_COLUMNS)
    parser.add_argument("--require-column", action="append", default=[])
    parser.add_argument("--unit", action="append", default=[], metavar="COLUMN=UNIT")
    parser.add_argument("--source-claim", help="Unverified provenance claim, retained separately")
    args = parser.parse_args(argv)
    units = {}
    for value in args.unit:
        if "=" not in value or not all(value.split("=", 1)):
            parser.error("--unit requires nonempty COLUMN=UNIT")
        key, unit = value.split("=", 1)
        units[key] = unit
    results = []
    for path in args.paths:
        try:
            results.append(audit_csv(path, args.time_basis, args.require_column, units, args.source_claim))
        except (OSError, UnicodeError, csv.Error, ValueError) as exc:
            results.append({"provenance": {"local_path": str(path)}, "readiness": {"status": "not_established", "accepted_for_rl_or_deployment": False}, "violations": [{"code": "input_error", "detail": str(exc)}]})
    print(json.dumps({"format_version": 1, "streams": results}, indent=2, allow_nan=False))
    # This is an integrity-only exit status, NEVER readiness/acceptance.
    return 2 if any(item["violations"] for item in results) else 0


if __name__ == "__main__":
    raise SystemExit(main())
