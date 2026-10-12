#!/usr/bin/env python3
"""Author self-test using explicitly supplied local input maps; no native execution."""
import argparse,copy,json,os,shutil,subprocess,sys,tempfile
from pathlib import Path
import portable_replay as p

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--source-map',type=Path,required=True);ap.add_argument('--archive-roots',nargs='+',type=Path,required=True);ap.add_argument('--raw-output',type=Path,required=True);ap.add_argument('--summary',type=Path,required=True);args=ap.parse_args()
 if args.raw_output.exists() or args.summary.exists():raise SystemExit('Use new result paths; existing evidence is preserved')
 args.raw_output.mkdir(parents=True);root=args.raw_output.resolve();entry=Path(p.__file__).resolve();manifest_path=entry.with_name('INPUT_MANIFEST.json');m=p.load_manifest(manifest_path);source_map=p.load_json(args.source_map)['sources'];archives=root/'supplied_archives';archives.mkdir();cases=[]
 def link_copy(src,dst):
  dst.parent.mkdir(parents=True,exist_ok=True)
  try:os.link(src,dst)
  except OSError:shutil.copyfile(src,dst)
 for a in m['archives']:
  found=[q/a['filename'] for q in args.archive_roots if (q/a['filename']).is_file()]
  if len(found)!=1:raise RuntimeError('Need exactly one source archive: '+a['filename'])
  link_copy(found[0],archives/a['filename'])
 identity={'entry_sha256':p.sha256(entry),'manifest_sha256':p.sha256(manifest_path),'fragments':m['parts']}
 def run(label,w,r,profile='t3b',import_archives=False,manifest=manifest_path,expected=0,needle=None):
  out=root/'reports'/label;cmd=[sys.executable,str(entry),'--manifest',str(manifest),'--workspace-root',str(w),'--runtime-root',str(r),'--profile',profile,'--output',str(out),'--dry-run']
  if import_archives:cmd+=['--archives-root',str(archives)]
  result=subprocess.run(cmd,text=True,capture_output=True);(root/(label+'.log')).write_text(result.stdout+result.stderr)
  if result.returncode!=expected:raise RuntimeError(label+' unexpected status '+str(result.returncode))
  report=p.load_json(out/('verification.json' if expected==0 else 'failure.json'))
  if needle and needle not in report.get('error',''):raise RuntimeError(label+' missing expected rejection '+needle)
  compact={k:v for k,v in report.items() if k not in ('files','error')};compact.update(test=label,expected_exit=expected,actual_exit=result.returncode)
  if needle:compact['expected_rejection']=needle
  if expected==0:
   compact['ordered_input_identities_sha256']=__import__('hashlib').sha256(p.canonical([{k:x[k] for k in ('id','logical_path','sha256','bytes')} for x in report['files']]).encode()).hexdigest()
  cases.append(compact)
  return report
 layouts=[(root/'layout_A/data',root/'layout_A/runtime'),(root/'unrelated_B/nested/request_assets',root/'unrelated_B/dependency_tree')]
 for n,(w,r) in enumerate(layouts):
  w.mkdir(parents=True);r.mkdir(parents=True)
  for a in m['assets']:
   if 'source_archive' not in a:link_copy(Path(source_map[a['id']]),p.resolve_reference(a['path'],w,r))
  run('relocated_'+str(n+1),w,r,import_archives=True)
 w,r=layouts[1];run('second_profile_t2',w,r,profile='t2',import_archives=True)
 model=next(a for a in m['assets'] if a['id']==m['model_asset']);mp=p.resolve_reference(model['path'],w,r);mp.unlink();run('missing_model',w,r,expected=2,needle='MISSING_FILE');link_copy(Path(source_map[model['id']]),mp)
 lib=next(a for a in m['assets'] if a['role']=='external_native_runtime');lp=p.resolve_reference(lib['path'],w,r);lp.unlink();run('missing_native_dependency',w,r,expected=2,needle='MISSING_FILE');link_copy(Path(source_map[lib['id']]),lp)
 wrong=copy.deepcopy(m);wrong.pop('parts',None);next(a for a in wrong['assets'] if a['id']==m['model_asset'])['sha256']='0'*64;bad=root/'wrong_model_hash_manifest.json';bad.write_text(json.dumps(wrong));run('wrong_model_hash',w,r,manifest=bad,expected=2,needle='SHA256_MISMATCH')
 image=m['cases'][0]['frame_assets']['000000.png'];a=next(a for a in m['assets'] if a['id']==image);fp=p.resolve_reference(a['path'],w,r);fp.unlink();run('missing_original_png',w,r,expected=2,needle='MISSING_FILE');link_copy(Path(source_map[image]),fp)
 before=cases[0]['ordered_input_identities_sha256'];after=cases[1]['ordered_input_identities_sha256']
 if before!=after:raise RuntimeError('Root relocation changed input identities')
 if identity['entry_sha256']!=p.sha256(entry) or identity['manifest_sha256']!=p.sha256(manifest_path):raise RuntimeError('Entry changed during self-test')
 result={'status':'PASS_TWO_LAYOUTS_REAL_ASSETS_DRY_RUN_ONLY','identity':identity,'tests':cases,'same_input_identity_across_roots':before==after,'native_actor_executions':0,'inferences':0,'renders':0,'network_requests':0,'asset_mutations':'Only new test directories; original assets were read or hardlinked and never overwritten.','limits':['Two relocated layouts on the current host, not proof on another OS or ABI.','The opt-in --run-replay branch was not executed or qualified.','The supplied model and exact native runtime files are external dependencies, not published assets.']}
 args.summary.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({'status':result['status'],'positive_runs':3,'negative_runs':4,'assets_per_t3b_run':cases[0]['assets_verified'],'input_identity':before}))
if __name__=='__main__':main()
