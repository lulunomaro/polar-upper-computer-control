"""Text files must not carry stray control characters (measured defect, 2026-09-25).

One line of ``docs/GOAL_CONFORMANCE.md`` had four backticks eaten by shell escaping (backtick+e turned
into a bare "valuation", backtick+t into a literal TAB) plus an ESC character where "`ring_track`" had been
split across two lines.  The text still rendered as something plausible, which is why it survived a commit
and a test run -- a control character in prose is invisible until someone copies the line into a terminal.

This scans the text files for anything below 0x20 that is not a newline or a tab.  It is cheap and it is
the only way that class stays out: the corruption comes from the editing tool, not from the content.
"""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SUFFIXES = (".md", ".py", ".txt", ".json", ".yaml")
SKIP_PARTS = (".git", "site-packages", "__pycache__")


def test_no_text_file_carries_control_characters():
    offenders = []
    for path in sorted(ROOT.rglob("*")):
        if not path.is_file() or path.suffix not in SUFFIXES:
            continue
        if any(part in path.parts for part in SKIP_PARTS):
            continue
        try:
            text = path.read_text(encoding="utf8")
        except (UnicodeDecodeError, PermissionError):
            continue
        for number, line in enumerate(text.splitlines(), 1):
            for column, char in enumerate(line):
                if ord(char) < 32 and char != "\t":
                    offenders.append(f"{path.relative_to(ROOT)}:{number}:{column} {char!r}")
    assert not offenders, "control characters found (shell-escaping damage):\n" + "\n".join(offenders)
