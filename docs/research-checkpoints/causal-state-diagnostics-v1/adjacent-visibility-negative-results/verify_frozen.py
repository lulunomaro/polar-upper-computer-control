from pathlib import Path
import json,hashlib,gzip
R=Path(__file__).resolve().parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();m=json.loads((R/'SOURCE_FREEZE.json').read_text())
for n,h in m['files'].items():assert sha(R/n)==h,n
for x in json.loads((R/'RAW_GZIP_EQUIVALENCE.json').read_text()):
 with gzip.open(R/x['gzip'],'rb')as f:assert hashlib.sha256(f.read()).hexdigest()==x['raw_sha256']
print('PASS',len(m['files']),'files; all gzip raw identities exact')
