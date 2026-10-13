"""Read-only check of published text bytes. Never imports research code or writes."""
if not __debug__:raise SystemExit('Refuses -O/-OO before imports')
from pathlib import Path,PurePosixPath
import hashlib,json
R=Path(__file__).resolve().parent
m=json.loads((R/'VIEW_MANIFEST.json').read_text())
for rel,h in m['files'].items():
 p=PurePosixPath(rel)
 if p.is_absolute()or '..'in p.parts:raise SystemExit('Unsafe path')
 q=R/rel
 if not q.is_file()or hashlib.sha256(q.read_bytes()).hexdigest()!=h:raise SystemExit('Byte mismatch '+rel)
s=json.loads((R/'SELECTION_MANIFEST.json').read_text())
for rel,e in s['source_files'].items():
 if e['transformation']!='none'or e['original_sha256']!=e['published_sha256']or hashlib.sha256((R/rel).read_bytes()).hexdigest()!=e['original_sha256']:raise SystemExit('Original identity mismatch '+rel)
print(json.dumps({'status':'PASS_READONLY_VIEW_HASHES','published_payload_files':len(m['files']),'unchanged_original_records':len(s['source_files']),'scope':'No import of research modules, no compilation/inference/simulation or full dependency qualification'}))
