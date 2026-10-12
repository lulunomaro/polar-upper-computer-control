"""Read-only hashes; validates compressed equivalents without writing/decompressing files."""
from pathlib import Path
import gzip,hashlib,json
R=Path(__file__).resolve().parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
m=json.loads((R/'SOURCE_FREEZE.json').read_text())
for f in m['files']:
 if sha(R/f['path'])!=f['sha256']:raise RuntimeError('Frozen file drift: '+f['path'])
for f in m['raw_local_evidence_with_gzip_equivalents']:
 h=hashlib.sha256()
 with gzip.open(R/f['gzip_path'],'rb')as s:
  for chunk in iter(lambda:s.read(1048576),b''):h.update(chunk)
 if h.hexdigest()!=f['sha256']:raise RuntimeError('Compressed raw mismatch: '+f['path'])
 p=R/f['path']
 if p.exists()and sha(p)!=f['sha256']:raise RuntimeError('Local raw drift: '+f['path'])
print('PASS',len(m['files']),'frozen files;',len(m['raw_local_evidence_with_gzip_equivalents']),'raw/gzip equivalents; no actor execution')
