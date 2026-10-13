"""Preserve completed dynamic raw streams and byte-identical native input PNGs."""
from pathlib import Path
import argparse,gzip,hashlib,json,zipfile
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text())
def require(x,m):
 if not x:raise ValueError(m)
def archive(path,files,manifest,*,stored=False):
 if path.exists():
  with zipfile.ZipFile(path) as z:require(json.loads(z.read('MANIFEST.json'))==manifest,'Existing archive mismatch')
 else:
  with zipfile.ZipFile(path,'x',zipfile.ZIP_STORED if stored else zipfile.ZIP_DEFLATED,compresslevel=None if stored else 6) as z:
   for p,rel in files:z.write(p,rel)
   z.writestr('MANIFEST.json',json.dumps(manifest,indent=2)+'\n')
 return {'local_path':str(path.resolve()),'filename':path.name,'sha256':H(path),'bytes':path.stat().st_size}
def package(stage,group,out,qualification):
 out.mkdir(parents=True,exist_ok=True)
 if qualification:
  names=[role+'_repeat'+str(i) for role in ('baseline_40f7','combined_079a') for i in (1,2)];nframes=217;label='dynamic_stage1_native_qualification';require((group/'QUALIFICATION_PASSED.json').is_file(),'Qualification not complete')
 else:names=['dynamic_baseline_40f7','dynamic_combined_079a'];nframes=901;label=group.name
 files=[];meta=[]
 for name in names:
  d=group/name;s=read(d/'summary.json');require(s['status']=='completed' and not (d/'failure.json').exists(),'Incomplete episode');require(len(list((d/'input_frames').glob('*.png')))==nframes,'Incomplete original pixels')
  for f in sorted(d.rglob('*')):
   if f.is_file() and 'input_frames' not in f.relative_to(d).parts:files.append((f,'runs/'+name+'/'+str(f.relative_to(d))))
  audit=(group/(name+'_audit.json')) if qualification else group.parent.parent/(label+'_'+name.removeprefix('dynamic_')+'_audit.json')
  require(audit.is_file(),'Full per-episode audit missing');files.append((audit,'audits/'+audit.name))
 for rel in ('SOURCE_SNAPSHOT.json','runtime/registration/EXECUTION_LOCK.json','native_qualification/EVIDENCE_MANIFEST_SHA256.json','native_qualification/QUALIFICATION_PASSED.json','NATIVE_FREEZE_RESULT.json'):
  f=stage/rel;require(f.is_file(),'Identity/qualification evidence missing');files.append((f,'identity/'+rel))
 for f in sorted((stage/'registration').glob('*.json')):files.append((f,'registration/'+f.name))
 if qualification:
  for name in ('case.json','baseline_40f7_exact_repeat.json','combined_079a_exact_repeat.json','PROGRESS.json'):files.append((group/name,'qualification/'+name))
 else:files.append((group.parent.parent/'EXECUTION_BRIDGE.json','identity/EXECUTION_BRIDGE.json'))
 manifest={'kind':'actual_raw_evidence','native_qualification_only':qualification,'files':{rel:H(f) for f,rel in files}}
 logzip=out/(label+'_raw_logs_and_identity.zip');entry=archive(logzip,files,manifest);entry['kind']='logs';meta.append(entry)
 for name in names:
  d=group/name;groups=[];current=[];size=0
  for f in sorted((d/'input_frames').glob('*.png')):
   if current and size+f.stat().st_size>20*1024*1024:groups.append(current);current=[];size=0
   current.append(f);size+=f.stat().st_size
  if current:groups.append(current)
  for i,items in enumerate(groups,1):
   manifest={'kind':'original_delivered_pngs','episode':name,'case_sha256':read(d/'case.json')['case_sha256'],'summary_sha256':H(d/'summary.json'),'paired_raw_log_archive_sha256':H(logzip),'files':{'input_frames/'+f.name:H(f) for f in items}}
   entry=archive(out/(label+'_'+name+'_inputs_part%02d.zip'%i),[(f,'input_frames/'+f.name) for f in items],manifest,stored=True);entry.update(kind='pixels',episode=name,frames=len(items));meta.append(entry)
 require(sum(x.get('frames',0) for x in meta)==nframes*len(names),'Pixel total differs');index=out/(label+'_PACKAGE_INDEX.json');content=json.dumps(meta,indent=2)+'\n'
 if index.exists():require(index.read_text()==content,'Prior package index differs')
 else:index.write_text(content)
 return {'packages':len(meta),'frames':nframes*len(names),'total_bytes':sum(x['bytes'] for x in meta),'index':str(index.resolve())}
def main():
 p=argparse.ArgumentParser();p.add_argument('--stage',type=Path,required=True);p.add_argument('--group',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--qualification',action='store_true');a=p.parse_args();print(json.dumps(package(a.stage.resolve(),a.group.resolve(),a.out.resolve(),a.qualification)))
if __name__=='__main__':main()
