from pathlib import Path
import argparse,json,hashlib,subprocess,time,os,re,struct,importlib.util
R=Path(__file__).resolve().parent;W=R.parent;C=W/'autoaim-observation-conditioned-visibility-v1';O=W/'autoaim-adjacent-visibility-recovery-v1';Q=W/'autoaim-angular-continuous-q-candidate-v1';sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
specmod=importlib.util.spec_from_file_location('same_trace_compare',O/'compare_trace.py');module=importlib.util.module_from_spec(specmod);specmod.loader.exec_module(module)
ap=argparse.ArgumentParser();ap.add_argument('stage',choices=['mechanism','isolation','candidate']);args=ap.parse_args()
inputs=json.loads((Q/'INPUTS.json').read_text());m=json.loads((C/'BUILD_MANIFEST.json').read_text());config_identity=json.loads((C/'CONFIG_IDENTITY.json').read_text());head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';config=head/'configs/candidate.yaml';spec=json.loads((head/'configs/candidate_spec.json').read_text());env={**os.environ,**spec['environment'],'AUTOAIM_CONFIG':str(config),'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1'}

def gate():
 assert sha(C/'SOURCE_FREEZE.json')=='38c85e9c6a2a75b28298f2b7df8d5f1d928a018bb21a259baaa3cf311db7074b'
 for p,h in json.loads((C/'SOURCE_FREEZE.json').read_text())['files'].items():assert sha(C/p)==h,p
 for group in[inputs['files'],m['files']]:
  for p,h in group.items():assert sha(p)==h,p
 assert sha(config)==config_identity['configuration_sha256']
 text=config.read_text();block=text[text.index('detector:\n'):text.index('\ntracker:\n')];score=float(re.search(r'^  score_threshold: (.+)$',block,re.M)[1]);floor=struct.unpack('f',struct.pack('f',score))[0]
 assert score==config_identity['actually_parsed_NMS_score_threshold']and floor==config_identity['detector_float32_score_threshold_as_double']
 return {'config_sha256':sha(config),'actual_score_threshold':score,'actual_float32_score_floor':floor}

def run(stream,name):
 identities=gate() # Every native start checks config/hash/value and all input/object identities.
 binary=(O if name=='baseline'else C)/'bin'/name
 if name!='baseline':assert sha(binary)==m['binaries'][str(binary)]
 else:assert sha(binary)==m['files'][str(binary)]
 out=R/'runs'/stream['name']/name;out.mkdir(parents=True);(out/'tracking_mode').write_text(spec['runtime_mode_contents']);t=time.monotonic()
 with(out/'events.jsonl').open('x')as err:p=subprocess.run(['nice','-n','10',str(binary),str(head/'configs/candidate_executor.yaml')],input=Path(stream['requests']).read_bytes(),stdout=subprocess.PIPE,stderr=err,cwd=out,env=env,timeout=90)
 (out/'responses.jsonl').open('x').write(p.stdout.decode());rows=[json.loads(l)for l in p.stdout.splitlines()];old=(Q/'runs'/stream['name']/'t2/responses.jsonl').read_bytes();fields=set(json.loads(old.splitlines()[0]));assert p.returncode==0 and len(rows)==2501 and len(fields)==21 and all(set(x)==fields and x['inference_calls']==0 and not x['detector_executed']for x in rows)
 summary=module.summarize(out/'events.jsonl',name=='isolation')
 if name in['baseline','isolation']:assert p.stdout==old,'Original T2 native21 mismatch'
 if name=='baseline':assert summary['hashes']['causal_original']==module.summarize(Q/'runs'/stream['name']/'t2/events.jsonl')['hashes']['causal_original'],'Log-only T2 causal mismatch'
 if name=='isolation':
  base=(O/'runs'/stream['name']/'baseline')if stream['name']=='development03'else(R/'runs'/stream['name']/'baseline')
  bs=module.summarize(base/'events.jsonl');assert summary['hashes']['full']==bs['hashes']['full'],'Full independent P/state mismatch'
  assert summary['hashes']['causal']==bs['hashes']['causal'],'Unknown causal difference';assert summary['whole_commit_exact']and summary['t2_copy_commit_exact']and summary['truthful_pool_counts']
 result={'stream':stream['name'],'variant':name,'elapsed_s':time.monotonic()-t,'requests':2501,'native_fields':21,'zero_inference':True,'responses_sha256':sha(out/'responses.jsonl'),'events_sha256':sha(out/'events.jsonl'),'binary_sha256':sha(binary),'identities_checked_at_start':identities,'summary':summary}
 (out/'RESULT.json').open('x').write(json.dumps(result,indent=2)+'\n');print(stream['name'],name,'PASS',flush=True);return result

if args.stage=='mechanism':
 x=run(inputs['streams'][0],'isolation');s=x['summary'];decision=next(e for e in s['recovery']if e['control_ns']==2340000000);assert len(s['focused_transactions'])==1;tr=s['focused_transactions'][0];winner=decision['suggested'];g=[json.loads(l)for l in(R/'runs/development03/isolation/events.jsonl').open()if l.startswith('{')and 'observation_recovery_geometry'in l];g=[x for x in g if x['control_ns']==2340000000]
 ok=winner>=decision['t2_count']and tr['trials'][winner]['anchor']==3 and all(v for k,v in next(x for x in g if x['anchor']==3).items()if k in['front','depth','projected_complete','complete_accepted','regular','consistent'])
 (R/'MECHANISM_RESULT.json').open('x').write(json.dumps({'pass':ok,'scope':'Actual counterfactual native correct_trial from unchanged T2 prior; isolation commits T2. Not candidate closed-loop behavior or performance.','recovery':decision,'transaction':tr,'geometry':g},indent=2)+'\n');print('Mechanism',ok,flush=True)
 if not ok:raise SystemExit(2)
elif args.stage=='isolation':
 assert json.loads((R/'MECHANISM_RESULT.json').read_text())['pass']
 for s in inputs['streams'][1:]:run(s,'baseline');run(s,'isolation')
 (R/'ALL_ISOLATION_GATE.json').open('x').write(json.dumps({'status':'PASS7_STREAMS_2501_NATIVE21_AND_FULL_STATE_P','config_per_start':True},indent=2)+'\n')
else:
 assert json.loads((R/'ALL_ISOLATION_GATE.json').read_text())['status'].startswith('PASS7')
 for s in inputs['streams']:run(s,'candidate')
 (R/'CANDIDATE_RUNS_DONE.json').open('x').write(json.dumps({'status':'RAW_RUNS_ONLY_PENDING_FIXED_EVALUATION','streams':7},indent=2)+'\n')
