"""Fixed-input T1 behavior comparison; truth is offline scoring only."""
from pathlib import Path
import collections,json,math,hashlib
import numpy as np
r=Path(__file__).resolve().parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def events(p):return [json.loads(l) for l in p.open() if l.startswith('{')]
def stats(a):
 a=np.asarray(a,dtype=float)
 return {'n':len(a),'mean':float(np.mean(a)),'median':float(np.median(a)),'p95':float(np.quantile(a,.95)),'max':float(np.max(a))} if len(a) else {'n':0}
def omega(case,t):
 q=case['trajectory'];u=t-q['time_origin_ns']*1e-9
 return q['rotation_rate_bias_rad_s']+q['rotation_rate_amplitude_rad_s']*math.sin(2*math.pi*q['rotation_frequency_hz']*u+q['rotation_phase_rad'])
rows=[];focus=[]
for stream in json.loads((r/'INPUT_STREAMS.json').read_text()):
 p=r/'runs'/stream['name'];assert all((p/v/'check.json').exists() for v in ('baseline','isolation','candidate'))
 casepath=Path(stream['run'])/'case.json';case=json.loads(casepath.read_text());allv={}
 for v in ('baseline','isolation','candidate'):
  es=events(p/v/'trace.jsonl');frames={e['control_ns']:e for e in es if e['event']=='tracker_frame'};trs=[e for e in es if e['event']=='transaction_decision' and e['genre']==4]
  responses=events(p/v/'responses.jsonl');corrects={}
  if v=='baseline':
   for e in es:
    if e['event']=='model_state' and e['genre']==4:corrects[e['control_ns']]={'state':e['state'],'count':e['count'],'ready':e['converged'],'regular':e['stage']=='correct'}
  else:corrects={e['control_ns']:e['trials'][e['chosen']] for e in trs}
  selected=[e for e in trs if e['chosen']];conditional=[e for e in trs if e['suggested']]
  allv[v]={'frames':frames,'transactions':trs,'responses':responses,'states':corrects}
  metrics={'observed_frames':len(frames),'output_aimpoint_counts':dict(collections.Counter(len(e['aimpoints']) for e in frames.values())),
   'corrections':len(trs) if trs else len([e for e in es if e['event']=='association_shadow' and e['genre']==4]),
   'actual_substitutions':len(selected),'conditional_substitutions':len(conditional),
   'in_correct_reinitializations':sum(not e['trials'][e['chosen']]['regular'] for e in trs) if trs else None,
   'substitution_control_s':[e['control_ns']*1e-9 for e in selected],
   'tracking_ticks':sum(x['tracking'] for x in responses),'should_shoot_ticks':sum(x['should_shoot'] for x in responses),
   'full_model_omega_absolute_error_rad_s_scoring_window':stats([abs(e['rotation_speed']-omega(case,e['exposure_ns']*1e-9)) for e in frames.values() if len(e['aimpoints'])==4 and 2<=e['control_ns']*1e-9<22])}
  allv[v]['metrics']=metrics
 b=allv['baseline'];i=allv['isolation'];c=allv['candidate']
 assert b['responses']==i['responses'];assert b['frames']==i['frames']
 b['metrics']['in_correct_reinitializations']=i['metrics']['in_correct_reinitializations']
 common=sorted(set(b['states'])&set(c['states']));common=[ns for ns in common if ns in b['frames'] and 2e9<=ns<22e9]
 fullcommon=[ns for ns in b['frames'] if 2e9<=ns<22e9 and len(b['frames'][ns]['aimpoints'])==4 and len(c['frames'][ns]['aimpoints'])==4]
 paired={}
 for v in ('baseline','candidate'):
  st=allv[v]['states'];fr=allv[v]['frames'];paired[v]={'matched_post_correction_omega_absolute_error_rad_s':stats([abs(st[ns]['state'][7]-omega(case,b['frames'][ns]['exposure_ns']*1e-9)) for ns in common]),
   'matched_post_correction_xy_velocity_norm_m_s':stats([math.hypot(st[ns]['state'][3],st[ns]['state'][4]) for ns in common]),
   'matched_full_output_omega_absolute_error_rad_s':stats([abs(fr[ns]['rotation_speed']-omega(case,fr[ns]['exposure_ns']*1e-9)) for ns in fullcommon])}
 diff=[(a['time_s'],[k for k in a if a[k]!=bb[k]]) for a,bb in zip(b['responses'],c['responses']) if a!=bb]
 rows.append({'name':stream['name'],'case_sha256':sha(casepath),'metrics':{v:allv[v]['metrics'] for v in allv},'baseline_isolation_exact_responses':len(b['responses']),'baseline_isolation_exact_tracker_frames':len(b['frames']),'changed_candidate_response_ticks':len(diff),'first_difference':diff[0] if diff else None,'changed_response_fields':dict(collections.Counter(k for _,ks in diff for k in ks)),'paired_scoring_window':paired})
 if stream['name']=='dynamic_stage1_03_sine_reversing_3.5m_s131071__combined':
  for v in ['isolation','candidate']:
   for e in allv[v]['transactions']:
    if e['control_ns'] in [4950000000,4980000000,6590000000,6620000000]:
     focus.append({'variant':v,'control_s':e['control_ns']*1e-9,'prior_state':e['prior_state'],'prior_count':e['prior_count'],'chosen':e['chosen'],'suggested':e['suggested'],'trials':[{k:t[k] for k in ['anchor','regular','count','ready','fit','motion','accepted_mask','state']} for t in e['trials']]})
result={'status':'FIXED_INPUT_BEHAVIOR_COMPARISON','definitions':{'input':'12 archived camera streams; original old/combined name denotes camera-source, all three algorithms use combined079a base. No rerender or feedback.','count_scope':'output counts, correction/substitution/reset counts, tracking/should_shoot ticks, and response differences cover the entire archived 0-25s stream. Only explicitly named error metrics use the scoring window.','score_window':'original predeclared control-time 2 <= t < 22 seconds, truth omega evaluated at archived exposure timestamp from unchanged case analytic trajectory.','truth_use':'case.json is loaded only by this analysis. Neither the candidate nor replay request receives truth.','velocity':'all six dynamic targets have prescribed zero xy center velocity; norm measures inferred spurious translation, independent of physical plate labeling.','paired':'post-state metrics include only times with both main id4 correction states; full-output metrics separately condition on both variants producing four points to show availability bias.','limits':['Candidate changes future state even on the same frozen inputs; isolation is the same-prior conditional experiment.','More full-model outputs are availability, not proven correctness, more hits, or permission to shoot.','Actual candidate local board IDs may differ after earlier substitutions; no physical identity accuracy claim.','Timing logs include large diagnostic JSON output and are not production runtime qualification.']},'rows':rows,'known_onsets_and_next_frames':focus}
(r/'DYNAMIC_COMPARISON.json').write_text(json.dumps(result,indent=2)+'\n')
for x in rows:
 b=x['metrics']['baseline'];c=x['metrics']['candidate'];p=x['paired_scoring_window'];print(x['name'],'subs',c['actual_substitutions'],'reset',b['in_correct_reinitializations'],c['in_correct_reinitializations'],'full',b['output_aimpoint_counts'].get(4,0),c['output_aimpoint_counts'].get(4,0),'paired omega MAE',round(p['baseline']['matched_post_correction_omega_absolute_error_rad_s']['mean'],5),round(p['candidate']['matched_post_correction_omega_absolute_error_rad_s']['mean'],5))
