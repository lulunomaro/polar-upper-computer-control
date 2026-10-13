from pathlib import Path
import json,hashlib,gzip,shutil
R=Path(__file__).resolve().parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();out=R/'evidence_gzip';out.mkdir();eq=[];known={}
for p in sorted(R.rglob('*.jsonl')):
 if p.stat().st_size<100000:continue
 h=sha(p)
 if h not in known:
  target=out/(h+'.jsonl.gz')
  with p.open('rb')as f,target.open('xb')as to,gzip.GzipFile(filename='',fileobj=to,mode='wb',mtime=0)as gz:shutil.copyfileobj(f,gz)
  with gzip.open(target,'rb')as z:assert hashlib.sha256(z.read()).hexdigest()==h
  known[h]=str(target.relative_to(R))
 q=R/known[h];eq.append({'raw_logical_path':str(p.relative_to(R)),'raw_sha256':h,'gzip':known[h],'gzip_sha256':sha(q)})
(R/'RAW_GZIP_EQUIVALENCE.json').open('x').write(json.dumps(eq,indent=2)+'\n')
files={}
for p in sorted(R.rglob('*')):
 if not p.is_file()or '__pycache__'in p.parts or 'bin'in p.relative_to(R).parts or p.suffix=='.o'or p.name in['test_visibility','SOURCE_FREEZE.json']:continue
 if p.suffix=='.jsonl'and p.stat().st_size>=100000:continue
 files[str(p.relative_to(R))]=sha(p)
(R/'SOURCE_FREEZE.json').open('x').write(json.dumps({'status':'PRECONDITIONS_ONLY_PAUSED_FOR_LATEST_REAL_DATA_REVIEW_NO_NATIVE_PERFORMANCE_RUNS','files':files,'reconstruct_raw':'RAW_GZIP_EQUIVALENCE.json preserves logical paths/hash for all deduplicated gzip raw logs','independent_review':'source/helper reviewed; final fixtures/output review pending'},indent=2)+'\n')
print('FILES',len(files),'FREEZE',sha(R/'SOURCE_FREEZE.json'),'unique gzip',len(known),'logical logs',len(eq),'gz bytes',sum((R/x).stat().st_size for x in known.values()))
