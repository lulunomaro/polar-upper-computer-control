#!/usr/bin/env python3
"""Optional integration check using user-supplied real local evidence ZIPs.

Restores once into a disposable temporary directory, checks each output SHA,
then removes that directory. Never invokes the original runtime or validator.
"""
import argparse
import json
from pathlib import Path
import tempfile

from restore_dynamic_evidence import restore, sha_file


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--index", type=Path, action="append", required=True)
    parser.add_argument("--archives", type=Path, nargs="+", action="extend", required=True)
    parser.add_argument("--case", action="append", default=[])
    parser.add_argument("--qualification", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="dynamic-evidence-real-test-") as parent:
        output = Path(parent) / "restored"
        report = restore(args.index, args.archives, args.case, args.qualification, output=output)
        for entry in report["files"]:
            assert sha_file(output / entry["restored_relative_path"]) == entry["sha256"], entry["member"]
        assert json.loads((output / "RESTORE_REPORT.json").read_text()) == report
        result = {
            "status": "passed", "check": "Real archive restore and output-byte SHA equivalence",
            "verified_original_file_count": report["verified_original_file_count"],
            "verified_original_bytes": report["verified_original_bytes"],
            "verified_input_png_count": report["verified_input_png_count"],
            "groups": report["groups"],
            "output_policy": "Temporary directory automatically removed after verification",
            "runtime_or_model_execution": False, "png_decoding": False,
        }
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
