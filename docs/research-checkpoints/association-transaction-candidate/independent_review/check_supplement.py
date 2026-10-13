from pathlib import Path
import hashlib,json,numpy as np,math
r=Path(__file__).resolve().parents[1];w=r.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def rows(p):return [[float(x) for x in s.split(',')] for s in p.read_text().splitlines() if s and s[0].isdigit() and ',' in s]
def events(p):return [json.loads(s) for s in p.read_text().splitlines() if s.startswith('{')]
base=rows(w/'independent-aim-review/motion_guarded.csv');arrays={'baseline':base,'isolation':rows(r/'motion_isolation_trace.jsonl'),'candidate':rows(r/'motion_candidate_trace.jsonl')}
for e in json.loads((r/'LEGAL_REVERSAL_TRANSIENT.json').read_text()):
 a=[x for x in arrays[e['variant']] if x[0]==e['scenario'] and x[1]<0];assert e['frames181_195']==a[181:196];assert e['first_post_reversal_positive_omega_frame']==next(int(x[2]) for x in a if x[2]>180 and x[10]>0)
meta=None;allpairs=[]
for e in events(w/'association-shadow-audit/motion_trace.jsonl'):
 if e['event']=='math_input':meta=e
 elif e['event'] in ['shadow_post','model_state']:allpairs.append({'meta':meta,'event':e})
for e in json.loads((r/'LEGAL_REVERSAL_PRIOR_VALIDITY.json').read_text()):assert e in allpairs
es=events(r/'runs/dynamic_stage1_03_sine_reversing_3.5m_s131071__combined/baseline/trace.jsonl');posts=[e for e in es if e['event']=='shadow_post' and e['genre']==4]
for e in json.loads((r/'KNOWN_ONSET_PREVIOUS_POSTERIOR.json').read_text()):
 assert e['previous_actual_posterior']==max((x for x in posts if x['control_ns']<e['onset_ns']),key=lambda x:x['control_ns'])
# Reproduce the construction scripts in memory; no frozen source/identity writes.
writeback={};origread=Path.read_bytes;origwrite=Path.write_text;origtext=Path.read_text
allowed={r/'source/module/tracker/model/robot.cpp',r/'IMPLEMENTATION_IDENTITY.json',r/'AMENDED_SOURCE_IDENTITY.json'}
def rb(p):return writeback[p] if p in writeback else origread(p)
def rt(p,*args,**kwargs):return writeback[p].decode() if p in writeback else origtext(p,*args,**kwargs)
def wt(p,s,*args,**kwargs):
 assert p in allowed,p;writeback[p]=s.encode();return len(s)
try:
 Path.read_bytes=rb;Path.read_text=rt;Path.write_text=wt
 for f in ['implement_candidate.py','amend_numeric.py']:
  exec(compile(origtext(r/f),str(r/f),'exec'),{'__file__':str(r/f),'__name__':'__main__'})
finally:Path.read_bytes=origread;Path.read_text=origtext;Path.write_text=origwrite
assert writeback[r/'source/module/tracker/model/robot.cpp']==(r/'source/module/tracker/model/robot.cpp').read_bytes()
result={'status':'PASS_READONLY_SUPPLEMENTS_AND_INMEMORY_SOURCE_REPRO','transient_records_verified':12,'prior_validity_raw_records_verified':36,'known_previous_posterior_records_verified':2,'construction_scripts_reproduce_exact_robot_cpp':True,'supplement_hashes':{f:sha(r/f) for f in ['README.md','LEGAL_REVERSAL_TRANSIENT.json','LEGAL_REVERSAL_PRIOR_VALIDITY.json','KNOWN_ONSET_PREVIOUS_POSTERIOR.json','CAUSAL_NEXT_OBSERVATION.json','causal_next_observation.py']},'limits':['CAUSAL_NEXT_OBSERVATION is exploratory unrestricted-pixel-distance analysis (board pairs grouped in sorted-bar order), not a validated temporal selector. Hash retained, not counted as independent T2 qualification.','Previous-posterior consistency is an existing proxy, not probability calibration or ground-truth identity.']}
(r/'independent_review/SUPPLEMENTAL_REVIEW.json').write_text(json.dumps(result,indent=2)+'\n');print(result)
