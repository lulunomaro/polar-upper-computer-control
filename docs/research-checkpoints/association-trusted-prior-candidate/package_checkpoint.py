from pathlib import Path
import hashlib,json,zipfile,os
r=Path(__file__).resolve().parent;w=r.parent
signoff=r/'independent_review/FINAL_REVIEW_SIGNOFF.json';assert signoff.exists(),'independent signoff required before checkpoint package'
files=[]
for root,dirs,names in os.walk(r,followlinks=False):
 dirs[:]=[d for d in dirs if d not in ['__pycache__','deps'] and not (Path(root)/d).is_symlink()]
 for n in names:
  p=Path(root)/n
  if p.suffix in ['.py','.cpp','.hpp','.patch','.md','.json','.jsonl','.log'] and p.name!='CHECKPOINT_PACKAGE_MANIFEST.json':files.append(p)
for name in ['candidate','isolation']:files.append(r/'formal_actor'/('rmcs_formal_'+name))
manifest={'stage':'T2 fixed-input-qualified candidate for bounded controlled evaluation only','files':{str(p.relative_to(r)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)},'limits':'Original input actors/PNG, dependency trees, model assets and most build objects are separately identified, not embedded. Formal actor binaries need the original signed shared libraries/configs and wrapper. Not a machine image or production deployment.'}
mp=r/'CHECKPOINT_PACKAGE_MANIFEST.json';mp.write_text(json.dumps(manifest,indent=2)+'\n');results=[]
for label,chosen in [('compact',[p for p in files if p.suffix!='.jsonl' and 'runs' not in p.relative_to(r).parts and not p.name.startswith('rmcs_formal_')]),('full',files)]:
 dest=w/f'RoboMaster-T2-trusted-prior-{label}-20261012.zip'
 with zipfile.ZipFile(dest,'w',zipfile.ZIP_DEFLATED,compresslevel=3) as z:
  for p in sorted([*chosen,mp]):z.write(p,str(Path(r.name)/p.relative_to(r)))
 with zipfile.ZipFile(dest) as z:
  assert z.testzip() is None
  for name in z.namelist():
   rel=name.removeprefix(r.name+'/')
   if rel in manifest['files']:assert hashlib.sha256(z.read(name)).hexdigest()==manifest['files'][rel]
 for p in chosen:assert hashlib.sha256(p.read_bytes()).hexdigest()==manifest['files'][str(p.relative_to(r))]
 results.append({'path':str(dest),'bytes':dest.stat().st_size,'sha256':hashlib.sha256(dest.read_bytes()).hexdigest(),'entries':len(chosen)+1})
(w/'RoboMaster-T2-package-result.json').write_text(json.dumps(results,indent=2)+'\n');print(json.dumps(results,indent=2))
