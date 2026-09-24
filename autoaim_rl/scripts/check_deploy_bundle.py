"""Is the file list we would copy onto the robot closed under its own imports?

    python scripts/check_deploy_bundle.py

The Isaac line learned this the expensive way: the NUC trial copied ``sim2real/autoaim_pipeline.py`` and
the ONNX into the container by hand, and anything that module imported had to be remembered.  The twin
line has no node yet, but its loop, its adaptor and the bridge are written; this checks that
``deployment/bundle.txt`` names every local file those modules need, transitively, so the eventual node is
a copy of a list rather than a memory exercise.

Exits 1 when the manifest is missing something (and prints what to add) or names a file that does not
exist; data files (the ONNX, the sidecar, the configs the loaders read) are checked for existence too.
"""

from __future__ import annotations

import argparse
import ast
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

MANIFEST = ROOT / "deployment" / "bundle.txt"


def read_manifest(path: Path = MANIFEST) -> list[str]:
    entries = []
    for line in path.read_text(encoding="utf8").splitlines():
        line = line.split("#", 1)[0].strip()
        if line:
            entries.append(line)
    return entries


def local_imports(path: Path) -> set[str]:
    """Module names imported by ``path`` that resolve to a file inside this repository."""

    tree = ast.parse(path.read_text(encoding="utf8"))
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module and node.level == 0:
            names.add(node.module)
    out = set()
    for name in names:
        candidate = ROOT / Path(*name.split("."))
        if (candidate.with_suffix(".py")).exists() or (candidate / "__init__.py").exists():
            out.add(name)
    return out


def resolve(name: str) -> Path:
    candidate = ROOT / Path(*name.split("."))
    if (candidate.with_suffix(".py")).exists():
        return candidate.with_suffix(".py")
    return candidate / "__init__.py"


def closure(entries: list[str]) -> set[str]:
    """Every local module file reachable from the manifest's python entries."""

    needed: set[str] = set()
    queue: list[str] = []
    for entry in entries:
        if entry.endswith(".py"):
            queue.append(entry)
    while queue:
        relative = queue.pop()
        if relative in needed:
            continue
        if not (ROOT / relative).exists():       # reported separately as MISSING FILE by main()
            continue
        needed.add(relative)
        for name in local_imports(ROOT / relative):
            for candidate in (name, f"{name}.__init__"):
                path = resolve(candidate)
                if path.exists():
                    queue.append(str(path.relative_to(ROOT)).replace("\\", "/"))
                    break
    return needed


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", default=str(MANIFEST))
    args = ap.parse_args(argv)
    manifest_path = Path(args.manifest)
    if not manifest_path.exists():
        print(f"[bundle] missing {manifest_path}")
        return 1
    entries = read_manifest(manifest_path)
    missing_files = [e for e in entries if not (ROOT / e).exists()]
    needed = closure(entries)
    declared = {e for e in entries if e.endswith(".py")}
    gaps = sorted(needed - declared)
    print(f"[bundle] {manifest_path.name}: {len(entries)} entries, {len(needed)} python modules reachable")
    for entry in entries:
        print(f"[bundle]   {entry}")
    for path in missing_files:
        print(f"[bundle] MISSING FILE: {path}")
    for path in gaps:
        print(f"[bundle] NOT DECLARED (imported by a declared module): {path}")
    if missing_files or gaps:
        return 1
    print("[bundle] closed: every local import is accounted for")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
