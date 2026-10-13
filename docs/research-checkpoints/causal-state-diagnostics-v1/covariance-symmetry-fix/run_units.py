from pathlib import Path
import hashlib,json,subprocess,os,time
R=Path(__file__).resolve().parent;W=R.parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
m=json.loads((R/'BUILD_MANIFEST.json').read_text());config=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/configs/candidate.yaml';rows=[]
for name,binary,expected in [('baseline',Path(m['baseline_lifecycle_binary']['path']),m['baseline_lifecycle_binary']['sha256']),('candidate',R/'bin/candidate_lifecycle',next(x['binary_sha256']for x in m['links']if x['name']=='lifecycle'))]:
 if sha(binary)!=expected:raise RuntimeError('Lifecycle binary mismatch')
 out=R/('lifecycle_'+name);out.mkdir();start=time.monotonic();cmd=[str(binary),str(config),str(out)]
 with(out/'stdout.log').open('x')as so,(out/'stderr.log').open('x')as se:p=subprocess.run(cmd,stdout=so,stderr=se,timeout=20,env=dict(os.environ,ASAN_OPTIONS='detect_leaks=0',UBSAN_OPTIONS='halt_on_error=1',OMP_NUM_THREADS='1'))
 rows.append({'variant':name,'command':cmd,'elapsed_s':time.monotonic()-start,'exit_code':p.returncode,'stdout':(out/'stdout.log').read_text(),'binary_sha256':sha(binary),'stderr_sha256':sha(out/'stderr.log')})
 if p.returncode or rows[-1]['stdout']!='PASS existing Robot lifecycle checks=90\n':raise RuntimeError('Lifecycle failed '+name)
micro=W/'autoaim-ekf-correctness-audit-v1';freeze=json.loads((micro/'SOURCE_FREEZE.json').read_text());ident={x['path']:x['sha256']for x in freeze['files']+freeze['local_binary_artifacts_excluded']}
for name in ['covariance_alias_test.cpp','covariance_alias_test']:
 if sha(micro/name)!=ident[name]:raise RuntimeError('Rounding micro fixture drift')
with(R/'ROUNDING_MICRO.log').open('x')as f:subprocess.run([str(micro/'covariance_alias_test')],stdout=f,stderr=f,check=True,timeout=10)
result={'status':'PASS_BASELINE_AND_CANDIDATE_90_PLUS_ROUNDING_MICRO','lifecycle_checks_each':90,'variants':rows,'microtest_source_sha256':sha(micro/'covariance_alias_test.cpp'),'microtest_binary_sha256':sha(micro/'covariance_alias_test'),'microtest_result':(R/'ROUNDING_MICRO.log').read_text(),'limits':'Existing lifecycle/test geometry objects have partial existing sanitizers; newly compiled RobotModel remains unsanitized. Not a full sanitizer run.'}
(R/'UNIT_RESULT.json').open('x').write(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
