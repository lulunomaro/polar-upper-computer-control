"""Read-only identity inventory. Does not start actors, image inference or rendering."""
from pathlib import Path
import json,hashlib,datetime,difflib,argparse,sys
ap=argparse.ArgumentParser();ap.add_argument('--workspace',type=Path,default=Path(__file__).resolve().parent.parent);ap.add_argument('--out',type=Path,required=True);args=ap.parse_args()
W=args.workspace.resolve();O=args.out.resolve();O.mkdir(parents=True,exist_ok=False)
H=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
read=lambda p:json.loads(Path(p).read_text())
manifest=read(H/'SOURCE_MANIFEST.json');checks=[];identities={}
for group,sub in [('upstream_files','upstream'),('candidate_files','candidate')]:
 rows=[]
 for x in manifest[group]:
  p=H/sub/x['path'];b=p.read_bytes(); actual=hashlib.sha256(b).hexdigest()
  row={'path':str(p.relative_to(W)),'sha256':actual,'sha256_matches':actual==x['sha256']}
  if x.get('git_blob_sha1'):row['git_blob_matches']=hashlib.sha1(b'blob '+str(len(b)).encode()+b'\0'+b).hexdigest()==x['git_blob_sha1']
  rows.append(row)
 identities[group]=rows
 checks.append({'group':group,'count':len(rows),'all_match':all(x['sha256_matches'] and x.get('git_blob_matches',True)for x in rows)})
for name in ['upstream','candidate']:
 sp=H/'configs'/f'{name}_spec.json';s=read(sp)
 for k in ['binary','executor_yaml','autoaim_config']:
  p=(sp.parent/s[k]).resolve();a=sha(p)
  identities[f'{name}_{k}']={'path':str(p.relative_to(W)),'sha256':a,'matches':a==s['sha256'][k]}
  checks.append({'name':f'{name}_{k}','all_match':a==s['sha256'][k]})
 p=(sp.parent/s['model_share']/'shenzhen-0526.onnx').resolve();a=sha(p)
 identities[f'{name}_model']={'path':str(p.relative_to(W)),'sha256':a,'bytes':p.stat().st_size,'matches':a==s['model_sha256']}
 checks.append({'name':f'{name}_model','all_match':a==s['model_sha256']})
t2=read(W/'autoaim-t2-stage1-regression/actor_qualification/FORMAL_BUILD_MANIFEST.json')
for v in t2['variants']:
 p=Path(v['link'][v['link'].index('-o')+1]);a=sha(p)
 identities['T2_formal_'+v['name']]={'path':str(p.relative_to(W)),'sha256':a,'matches':a==v['binary_sha256']}
 checks.append({'name':'T2_formal_'+v['name'],'all_match':a==v['binary_sha256']})
streams=read(W/'autoaim-angular-continuous-q-candidate-v1/INPUTS.json')['streams']; rr=[]
for st in streams:
 p=Path(st['requests']);rows=[json.loads(l)for l in p.read_text().splitlines()];rr.append({'name':st['name'],'path':str(p.relative_to(W)),'sha256':sha(p),'requests':len(rows),'stored_observations':sum('observation_replay'in x for x in rows),'source_run':str(Path(st['source_run']).relative_to(W)),'classification':st['kind']})
identities['numeric_streams']=rr
configdiff=''.join(difflib.unified_diff((H/'configs/upstream.yaml').read_text().splitlines(True),(H/'configs/candidate.yaml').read_text().splitlines(True),fromfile='original_upstream_fixture.yaml',tofile='079a_T2_fixture.yaml'))
(O/'CONFIG_DIFF.patch').write_text(configdiff)
refs=['autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/SOURCE_MANIFEST.json','autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/BUILD_QUALIFICATION.json','autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/build/upstream/build_manifest.json','autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/build/candidate/build_manifest.json','autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/main.cpp','autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/upstream_robot_translation.cpp','autoaim-t2-stage1-regression/actor_qualification/FORMAL_BUILD_MANIFEST.json','autoaim-angular-continuous-q-candidate-v1/BUILD_MANIFEST.json','autoaim-angular-continuous-q-candidate-v1/INPUTS.json','reversal-tracking-diagnosis/numeric_trace_main.cpp','upper-refresh-20261012-1932/commit.json','upper-refresh-20261012-1932/SMALL_FILE_MANIFEST.json','upper-refresh-20261012-1932/CAMERA80_LOG_RECALC.json']
identities['references']={x:sha(W/x)for x in refs if (W/x).is_file()}
r={'created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'scope':'read-only hashes and saved stream inventory; no actor executions','upstream_commit':manifest['upstream_commit'],'checks':checks,'all_pass':all(x['all_match']for x in checks),'identities':identities}
(O/'INVENTORY.json').write_text(json.dumps(r,indent=2)+'\n');print(json.dumps({'all_pass':r['all_pass'],'checks':checks,'streams':rr},indent=2))

if not r['all_pass']:raise SystemExit(1)
