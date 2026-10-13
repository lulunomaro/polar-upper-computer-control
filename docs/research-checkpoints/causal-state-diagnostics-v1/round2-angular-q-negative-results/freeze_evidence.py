from pathlib import Path
import gzip,json,hashlib
R=Path(__file__).resolve().parent;sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest();raw=[]
for p in sorted(R.rglob('*')):
 if not p.is_file()or'__pycache__'in p.parts or p.suffix=='.gz':continue
 if p.suffix=='.jsonl'or(p.suffix=='.json'and p.stat().st_size>200000):
  g=Path(str(p)+'.gz')
  with g.open('xb')as f:
   with gzip.GzipFile(filename='',mode='wb',fileobj=f,mtime=0,compresslevel=6)as z:
    with p.open('rb')as inp:
     for b in iter(lambda:inp.read(1048576),b''):z.write(b)
  raw.append({'path':str(p.relative_to(R)),'sha256':sha(p),'bytes':p.stat().st_size,'gzip_path':str(g.relative_to(R))})
exclude={x['path']for x in raw};files=[]
for p in sorted(R.rglob('*')):
 rel=str(p.relative_to(R))
 if not p.is_file()or p.suffix=='.o'or'bin'in p.parts or'__pycache__'in p.parts or rel in exclude or p.name=='SOURCE_FREEZE.json':continue
 files.append({'path':rel,'sha256':sha(p),'bytes':p.stat().st_size})
m={'schema':'rmcs.continuous-angular-q-failed-candidate.freeze.v1','scope':'One preregistered candidate rejected; private negative-results research only','publication':'All files entries plus this manifest; no raw PNG/model/binary; do not replace production or main','independent_review':'pending final output review; contract review completed separately','files':files,'raw_local_evidence_with_gzip_equivalents':raw}
(R/'SOURCE_FREEZE.json').open('x').write(json.dumps(m,indent=2)+'\n');print('freeze',sha(R/'SOURCE_FREEZE.json'),'files',len(files),'raw/gzip',len(raw))
