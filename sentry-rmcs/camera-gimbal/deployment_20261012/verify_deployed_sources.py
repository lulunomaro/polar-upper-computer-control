#!/usr/bin/env python3
"""Run inside the vision container to check its pinned package source bytes."""
import hashlib
import json
from pathlib import Path
import sys

manifest = json.loads(Path(sys.argv[1]).read_text())
prefix = 'sentry-rmcs/rmcs_ws/src/rmcs_auto_aim_v2/'
package = Path('/ws/src/rmcs_auto_aim_v2')
checked = 0
expected_source = set()
for name, sha in manifest['source_files_sha256'].items():
    if not name.startswith(prefix):
        continue
    relative = name[len(prefix):]
    actual = package / relative
    if not actual.is_file() or hashlib.sha256(actual.read_bytes()).hexdigest() != sha:
        raise SystemExit('Source mismatch: ' + name)
    if relative.startswith('src/'):
        expected_source.add(relative)
    checked += 1
actual_source = {p.relative_to(package).as_posix()
                 for p in (package / 'src').rglob('*') if p.is_file()}
extras = sorted(actual_source - expected_source)
if extras:
    raise SystemExit('Unregistered source files: ' + ', '.join(extras))
print(json.dumps({'status': 'passed', 'package_files_checked': checked,
                  'unregistered_source_files': extras,
                  'production_commit': manifest['production_commit']}))
