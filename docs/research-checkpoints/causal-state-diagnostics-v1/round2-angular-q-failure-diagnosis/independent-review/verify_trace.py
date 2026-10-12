from pathlib import Path
import json,hashlib,collections,math
W=Path(__file__).resolve().parent.parent;R=W/'autoaim-continuous-q-failure-diagnosis-v1';O=Path(__file__).resolve().parent;Q=W/'autoaim-angular-continuous-q-candidate-v1'
read=lambda p:[json.loads(l)for l in Path(p).open()if l.startswith('{')]
assert (R/'replay/responses.jsonl').read_bytes()==(Q/'runs/development03/candidate/responses.jsonl').read_bytes()
a=read(R/'replay/responses.jsonl');assert len(a)==2501 and all(len(x)==21 and not x['detector_executed']and x['inference_calls']==0 for x in a)
files={'t2':W/'autoaim-ekf-angular-observability-v1/replay/events.jsonl','candidate':R/'replay/events.jsonl'};d={};n=0;clamps=[];maxsum=0.;maxraw=0.
for variant,path in files.items():
 es=read(path);updates=collections.defaultdict(list);cs={e['control_ns']:e for e in es if e['event']=='model_correction_commit'and e['genre']==4};refs={e['control_ns']:e for e in read(Q/'runs/development03'/variant/'events.jsonl')if e['event']=='model_correction_commit'and e['genre']==4};assert cs==refs
 for e in es:
  if e['event']=='ekf_measurement_update'and e['genre']==4:updates[(e['control_ns'],e['trial_index'])].append(e)
 for ns,c in cs.items():
  us=updates[(ns,c['selected'])];total=0.
  for u in us:
   prior=u['prior_state'][7];after=u['posterior_state'][7];raw=sum(u['K'][28+i]*u['innovation_px'][i]for i in range(4));resid=after-prior-raw;total+=after-prior;n+=1
   if abs(resid)>1e-10:clamps.append({'variant':variant,'control_ns':ns,'bar':u['lightbar_id'],'residual':resid,'after':after})
   else:maxraw=max(maxraw,abs(resid))
  if us:maxsum=max(maxsum,abs(total-(c['omega_after']-c['omega_before'])))
 d[variant]={'commits':cs,'selected':{e['control_ns']:e for e in es if e['event']=='model_association_candidate'and e['selected']}}
assert maxsum<1e-10
reported=json.load(open(R/'ANALYSIS.json'));assert len(clamps)==len(reported['clamped_updates'])
for a,b in zip(clamps,reported['clamped_updates']):assert a['variant']==b['variant']and a['control_ns']==b['control_ns']and a['bar']==b['bar']and abs(a['residual']-b['clamp_residual_rad_s'])<1e-12
first_state=next(ns for ns,c in d['t2']['commits'].items()if any(c[k]!=d['candidate']['commits'][ns][k]for k in ['theta_after','omega_after']));first_pool=next(ns for ns,c in d['t2']['commits'].items()if c['candidate_count']!=d['candidate']['commits'][ns]['candidate_count']);first_anchor=next(ns for ns,c in d['t2']['selected'].items()if c['anchor']!=d['candidate']['selected'][ns]['anchor']);first_bars=next(ns for ns,c in d['t2']['selected'].items()if c['assigned_lightbars']!=d['candidate']['selected'][ns]['assigned_lightbars']);first_basis=next(ns for ns,c in d['t2']['commits'].items()if c['basis_epoch']!=d['candidate']['commits'][ns]['basis_epoch']);assert [first_state,first_anchor,first_pool,first_bars,first_basis]==[60000000,1030000000,1200000000,2480000000,3000000000]
out={'status':'PASS_BOUNDED_DIAGNOSTIC_IDENTITY_AND_UPDATE_CHRONOLOGY','responses':2501,'native_fields':21,'detector_calls':0,'both_model_commit_streams_equal_frozen_variants':True,'selected_updates_checked':n,'nonzero_clamp_updates':len(clamps),'max_unclamped_delta_error':maxraw,'max_selected_update_sum_error':maxsum,'chronology_ns':[first_state,first_anchor,first_pool,first_bars,first_basis],'limits':'Temporal chronology and algebra, not a controlled intervention proving necessity or sufficiency.'};(O/'TRACE_REVIEW.json').write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out,indent=2))
