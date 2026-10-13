"""Independent replay-report arithmetic using frozen plant integer-ns truth, offline only."""
from pathlib import Path
import json,math,hashlib,importlib.util,sys,collections
import numpy as np
r=Path(__file__).resolve().parents[1];w=r.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
p=w/'autoaim-dynamic-benchmark-stage1/runtime/dynamic_revision/motion.py';spec=importlib.util.spec_from_file_location('review_motion',p);plant=importlib.util.module_from_spec(spec);sys.modules[spec.name]=plant;spec.loader.exec_module(plant)
def events(p):return [json.loads(s) for s in p.open() if s.startswith('{')]
def stats(a):
 a=np.array(a);return {'n':len(a),'mean':float(a.mean()),'median':float(np.median(a)),'p95':float(np.quantile(a,.95)),'max':float(a.max())}
report=json.loads((r/'DYNAMIC_COMPARISON.json').read_text());entries={e['name']:e for e in json.loads((r/'INPUT_STREAMS.json').read_text())};allrows=[];worse=[]
for row in report['rows']:
 d=r/'runs'/row['name'];casepath=Path(entries[row['name']]['run'])/'case.json';assert sha(casepath)==row['case_sha256'];case=json.loads(casepath.read_text());motion=plant.motion_spec(case)
 traces={v:events(d/v/'trace.jsonl') for v in ['baseline','candidate','isolation']};frames={v:{x['control_ns']:x for x in e if x['event']=='tracker_frame'} for v,e in traces.items()};states={}
 states['baseline']={x['control_ns']:x['state'] for x in traces['baseline'] if x['event']=='model_state' and x['genre']==4}
 states['candidate']={x['control_ns']:x['trials'][x['chosen']]['state'] for x in traces['candidate'] if x['event']=='transaction_decision' and x['genre']==4}
 common=sorted(ns for ns in states['baseline'].keys()&states['candidate'].keys() if ns in frames['baseline'] and 2_000_000_000<=ns<22_000_000_000)
 full=[ns for ns in frames['baseline'] if 2_000_000_000<=ns<22_000_000_000 and len(frames['baseline'][ns]['aimpoints'])==len(frames['candidate'][ns]['aimpoints'])==4]
 paired={}
 for v in ['baseline','candidate']:
  truth=lambda ns:plant.sample_at_ns(motion,frames[v][ns]['exposure_ns'])['omega_rad_s']
  m={'matched_post_correction_omega_absolute_error_rad_s':stats([abs(states[v][ns][7]-truth(ns)) for ns in common]),'matched_post_correction_xy_velocity_norm_m_s':stats([math.hypot(states[v][ns][3],states[v][ns][4]) for ns in common]),'matched_full_output_omega_absolute_error_rad_s':stats([abs(frames[v][ns]['rotation_speed']-truth(ns)) for ns in full])}
  for k,st in m.items():
   for a,value in st.items():assert math.isclose(value,row['paired_scoring_window'][v][k][a],rel_tol=1e-12,abs_tol=1e-12),(row['name'],v,k,a)
  paired[v]=m
  tx=[x for x in traces[v] if x['event']=='transaction_decision'];metrics=row['metrics'][v]
  if v=='candidate':
   assert metrics['actual_substitutions']==sum(x['chosen']!=0 for x in tx)
   assert metrics['in_correct_reinitializations']==sum(not x['trials'][x['chosen']]['regular'] for x in tx)
  counts=collections.Counter(str(len(x['aimpoints'])) for x in frames[v].values());assert dict(counts)==metrics['output_aimpoint_counts']
 for k in paired['baseline']:
  for a in ['mean','p95','max']:
   left=paired['baseline'][k][a];right=paired['candidate'][k][a]
   if right>left+1e-12:worse.append({'input':row['name'],'metric':k,'stat':a,'baseline':left,'candidate':right})
 allrows.append({'input':row['name'],'matched_correction_frames':len(common),'matched_full_output_frames':len(full),'paired_metrics':paired,'case_sha256':sha(casepath)})
result={'status':'PASS_DYNAMIC_REPORT_ARITHMETIC_WITH_TRADEOFFS','verified_streams':len(allrows),'improved_post_omega_MAE_streams':sum(x['paired_metrics']['candidate']['matched_post_correction_omega_absolute_error_rad_s']['mean']<x['paired_metrics']['baseline']['matched_post_correction_omega_absolute_error_rad_s']['mean'] for x in allrows),'worse_metric_components':worse,'rows':allrows,'dynamic_report_sha256':sha(r/'DYNAMIC_COMPARISON.json'),'frozen_plant_sampler_sha256':sha(p),'scope':'Plant truth sampled at integer-nanosecond exposure, only in offline analysis. Paired post-correction and paired four-point-output subsets differ. Availability/correction/substitution/reset counters cover archived0-25s; error scoring is2<=control<22s. No uniform noninferiority or hit-rate claim.'}
(r/'independent_review/DYNAMIC_METRIC_REVIEW.json').write_text(json.dumps(result,indent=2)+'\n');print('PASS',len(allrows),'streams, adverse components',len(worse));print(worse)
