"""An entry point whose ``--help`` crashes is dead for discovery (measured 2026-09-25).

``python scripts/train_recurrent_ppo.py --help`` raised ``ValueError: incomplete format``: argparse
%-formats every help string, and two of them said "loses 65%" and "skips 20-25%".  Nobody noticed,
because the trainer is always invoked with flags -- but the flag list is exactly what a reader checks
the recipe against, so the traceback costs real time.  A sweep of all 32 scripts found this one.

This holds the line statically instead of shelling out to 32 interpreters: walk every
``add_argument`` help string and refuse a bare ``%``.
"""

from __future__ import annotations

import ast
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = sorted((ROOT / "scripts").glob("*.py"))
# argparse does ``help % params``, so a % must be doubled or open a named field like %(prog)s.
# The lookbehind matters: without it the *second* % of a correctly escaped ``%%`` is flagged.
_BARE_PERCENT = re.compile(r"(?<!%)%(?![%(])")


def _help_strings(path: Path):
    tree = ast.parse(path.read_text(encoding="utf8"))
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call) or getattr(node.func, "attr", None) != "add_argument":
            continue
        for keyword in node.keywords:
            if (keyword.arg == "help" and isinstance(keyword.value, ast.Constant)
                    and isinstance(keyword.value.value, str)):
                yield keyword.value.lineno, keyword.value.value


def test_no_help_string_would_crash_argparse():
    offenders = []
    for path in SCRIPTS:
        for lineno, text in _help_strings(path):
            match = _BARE_PERCENT.search(text)
            if match:
                snippet = text[max(0, match.start() - 30):match.start() + 20]
                offenders.append(f"{path.name}:{lineno}: ...{snippet!r}")
    assert not offenders, ("--help would raise ValueError; escape the % as %%:\n"
                           + "\n".join(offenders))


def test_the_percent_check_itself_is_right():
    """A guard on the guard: the first version flagged every correctly escaped ``%%`` as well."""

    assert _BARE_PERCENT.search("the OOD gate currently loses 65%")
    assert not _BARE_PERCENT.search("the OOD gate currently loses 65%%")
    assert not _BARE_PERCENT.search("%(prog)s [options]")


def test_the_scripts_the_conformance_index_tells_a_reader_to_run_exist():
    doc = (ROOT / "docs" / "GOAL_CONFORMANCE.md").read_text(encoding="utf8")
    # capture the whole relative path: the index cites both scripts/x.py and gimbal_lab/scripts/x.py
    named = set(re.findall(r"((?:[A-Za-z0-9_.]+/)*scripts/[A-Za-z0-9_]+\.py)", doc))
    assert named, "the index must name the scripts it tells a reader to run"
    missing = sorted(name for name in named if not (ROOT / name).exists())
    assert not missing, f"GOAL_CONFORMANCE.md points at scripts that do not exist: {missing}"
