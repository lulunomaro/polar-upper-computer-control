from pathlib import Path
import hashlib,json,zipfile
r=Path(__file__).resolve().parent;w=r.parent
# Do not duplicate executable/object build products; manifests retain their identities.
files=[p for p in r.rglob('*') if p.is_file() and '__pycache__' not in p.parts and p.suffix in ['.py','.cpp','.hpp','.md','.json','.jsonl','.log'] and p.name not in ['CHECKPOINT_PACKAGE_MANIFEST.json']]
manifest={'stage':'T1 rejected, evidence retained','files':{str(p.relative_to(r)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)},'limits':'Original fixed input actors, PNGs, toolchain objects and executable binaries are separately archived by identity, not all embedded. This is not a standalone machine image.'}
mp=r/'CHECKPOINT_PACKAGE_MANIFEST.json';mp.write_text(json.dumps(manifest,indent=2)+'\n')
results=[]
for label,chosen in [('compact',[p for p in files if p.suffix!='.jsonl' and 'runs' not in p.relative_to(r).parts]),('full',files)]:
 dest=w/f'RoboMaster-T1-transaction-{label}-20261012.zip'
 with zipfile.ZipFile(dest,'w',zipfile.ZIP_DEFLATED,compresslevel=3) as z:
  for p in sorted([*chosen,mp]):z.write(p,str(Path(r.name)/p.relative_to(r)))
 with zipfile.ZipFile(dest) as z:assert z.testzip() is None
 results.append({'path':str(dest),'bytes':dest.stat().st_size,'sha256':hashlib.sha256(dest.read_bytes()).hexdigest(),'entries':len(chosen)+1})
(w/'RoboMaster-T1-package-result.json').write_text(json.dumps(results,indent=2)+'\n');print(json.dumps(results,indent=2))
