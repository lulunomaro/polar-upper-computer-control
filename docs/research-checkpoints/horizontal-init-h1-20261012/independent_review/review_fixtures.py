from pathlib import Path
import json,hashlib,difflib,collections,re
W=Path(__file__).resolve().parent.parent;R=W/'autoaim-horizontal-init-candidate-v1';O=Path(__file__).resolve().parent
read=lambda p:json.loads(Path(p).read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
seal=read(R/'RECORDED_SUPPLEMENT_PREBUILD_SEAL.json')
for p,h in seal['files'].items():assert sha(p)==h,p
old=(W/'tracking-prediction-review/guarded_source/test/tracker_posterior_readiness_test.cpp').read_text();new=(R/'recorded_supplement.cpp').read_text();d=''.join(difflib.unified_diff(old.splitlines(True),new.splitlines(True),fromfile='original_recorded_fixture',tofile='supplement_historical_precondition_as_data'))
assert d==(R/'RECORDED_SUPPLEMENT_ONLY.patch').read_text();changes=[l for l in d.splitlines()if l.startswith(('+','-')) and not l.startswith(('+++','---'))];assert len(changes)==2 and 'rotation_speed < -10' in changes[0]and 'historical_wrong_trajectory_precondition'in changes[1]
def events(path):
 for l in path.open():
  if l.startswith('{'):yield json.loads(l)
def eh(path):
 h=hashlib.sha256();n=0
 for l in path.open('rb'):
  if not l.startswith(b'{'):continue
  e=json.loads(l)
  if e['event']=='init_geometry':continue
  h.update(l);n+=1
 return h.hexdigest(),n
supp=[]
for row in read(R/'RECORDED_SUPPLEMENT_RESULT.json')['runs']:
 v=row['variant'];p=R/'recorded_supplement'/v;assert row['exit']==0 and (p/'stdout.log').read_text()=='PASS checks=16\n'
 ev=list(events(p/'events.jsonl'));selected=[e for e in ev if e.get('event')=='model_correction_commit'and not e.get('speculative')and e['accepted']]
 rs=[e for e in selected if e['reason'].startswith('reinit_')];init=[e for e in ev if e.get('event')=='model_initialization'and e['accepted']and not e['speculative']]
 supp.append({'variant':v,'16_remaining_assertions_pass':True,'historical_precondition':[e for e in ev if e['event']=='historical_wrong_trajectory_precondition'],'internal_resets':[{'instance':e['instance_epoch'],'ns':e['control_ns'],'reason':e['reason'],'basis':e['basis_epoch']}for e in rs],'explicit_initializations':[{'instance':e['instance_epoch'],'ns':e['control_ns'],'reason':e['reason'],'basis':e['basis_epoch']}for e in init],'stderr_sha256':sha(p/'events.jsonl')})
assert eh(R/'recorded_supplement/baseline/events.jsonl')==eh(R/'recorded_supplement/isolation/events.jsonl')
assert (R/'fixtures/recorded_candidate/RESULT.json').is_file()and read(R/'fixtures/recorded_candidate/RESULT.json')['exit']==1
fixtures=[]
for kind in ['recorded','lifecycle','motion']:
 base=W/'autoaim-adjacent-visibility-recovery-v1/prerequisites_rev02'/f'{kind}_baseline';isolation=R/'fixtures'/f'{kind}_isolation'
 assert (base/'stdout.log').read_bytes()==(isolation/'stdout.log').read_bytes();assert eh(base/'events.jsonl')==eh(isolation/'events.jsonl')
 candidate=R/'fixtures'/f'{kind}_candidate';out=(candidate/'stdout.log').read_text()
 rec={'fixture':kind,'isolation_all_original_event_bytes_equal':True,'candidate_exit':read(candidate/'RESULT.json')['exit'],'stdout_sha256':sha(candidate/'stdout.log')}
 if kind=='lifecycle':assert out=='PASS existing Robot lifecycle checks=90\n';rec['candidate_checks']=90
 if kind=='motion':
  scenarios=[l for l in out.splitlines()if l.startswith('scenario=')];assert len(scenarios)==18
  vals=re.search(r'checks=(\d+) accuracy_assertion_failures=(\d+) readiness_false=(\d+)',out).groups();oldvals=re.search(r'checks=(\d+) accuracy_assertion_failures=(\d+) readiness_false=(\d+)',(base/'stdout.log').read_text()).groups();rec.update(scenarios=18,candidate_counts=vals,baseline_counts=oldvals,scope='diagnostic: inherited1406 failed accuracy assertions; candidate readiness_false4 vs baseline2, never call all-pass')
 fixtures.append(rec)
r={'verdict':'PASS_RETAINED_SAFETY_LIFECYCLE_WITH_ORIGINAL_RECORDED_FAILURE_AND_MOTION_LIMITATIONS','supplemental_diff_exactly_one_historical_precondition':True,'supplemental':supp,'fixtures':fixtures,'source_checks':len(seal['files']),'original_recorded_pass':False,'scope':'Independent read of sealed output and source; no extra native replay. Candidate not promoted.'}
(O/'FIXTURE_REVIEW.json').write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r,indent=2))
