from pathlib import Path
import json,math,hashlib,collections,sys
import numpy as np
R=Path(__file__).resolve().parent;W=R.parent;I=W/'autoaim-ekf-angular-observability-v1';Q=W/'autoaim-angular-continuous-q-candidate-v1'
if json.loads((R/'RESULT.json').read_text())['status']!='PASS_2501_X_21_BYTE_EXACT_FROZEN_FAILED_CANDIDATE':raise RuntimeError('Failed output identity gate')
read=lambda p:[json.loads(l)for l in p.open()if l.startswith('{')]
events={'t2':read(I/'replay/events.jsonl'),'candidate':read(R/'replay/events.jsonl')};commits={};updates={};attempts={};associations={};frames={};transactions={}
for v,es in events.items():
 commits[v]={x['control_ns']:x for x in es if x['event']=='model_correction_commit'and x['genre']==4};updates[v]=collections.defaultdict(list);attempts[v]=collections.defaultdict(list);associations[v]=collections.defaultdict(list);frames[v]={x['control_ns']:x for x in es if x['event']=='tracker_frame'}
 for x in es:
  if x['event']in('ekf_measurement_update','ekf_observation_attempt')and x['genre']==4:(updates if x['event']=='ekf_measurement_update'else attempts)[v][(x['control_ns'],x['trial_index'])].append(x)
  if x['event']=='model_association_candidate'and x['instance_epoch']==1:associations[v][x['control_ns']].append(x)
  if v=='candidate'and x['event']=='transaction_decision':transactions[x['control_ns']]=x
sys.path.insert(0,str(W/'autoaim-t2-stage1-regression/runtime'));from dynamic_revision.motion import motion_spec,sample_at_ns
truth=motion_spec(json.loads((W/'autoaim-t3b-stage1-regression/formal_results/dynamic_stage1_03_sine_reversing_3.5m_s131071/case.json').read_text()))
focused=[60000000,1030000000,1200000000,2310000000,2340000000,2370000000,2420000000,2450000000,2480000000,2590000000,2920000000,3000000000];out=[];allrows=[];max_sum_err=0;max_algebra_err=0;clamps=[]
for ns,b in commits['t2'].items():
 c=commits['candidate'][ns];frame=frames['t2'][ns];gt=sample_at_ns(truth,frame['exposure_ns']);row={'control_ns':ns,'exposure_ns':frame['exposure_ns'],'offline_true_omega_rad_s':gt['omega_rad_s'],'observed_complete_armors':len(frame['armors2d']),'variants':{},'aligned_update_delta_decomposition':[]}
 for v,commit in [('t2',b),('candidate',c)]:
  us=updates[v][(ns,commit['selected'])];aa=attempts[v][(ns,commit['selected'])];bars=[]
  for u in us:
   P=np.array(u['prior_P']).reshape(11,11);Po=np.array(u['posterior_P']).reshape(11,11);K=np.array(u['K']).reshape(11,4);e=np.array(u['innovation_px']);S=np.array(u['S']).reshape(4,4);d=K@e;Kwe=K[7]*e
   bars.append({'model_lightbar':u['lightbar_id'],'innovation_px':e.tolist(),'measurement_px':u.get('measurement_px'),'omega_gain_rad_s_per_px':K[7].tolist(),'omega_contribution_each_coordinate_rad_s':Kwe.tolist(),'omega_correction_rad_s':float(u['posterior_state'][7]-u['prior_state'][7]),'raw_gain_omega_correction_rad_s':float(d[7]),'omega_clamp_residual_rad_s':float(u['posterior_state'][7]-u['prior_state'][7]-d[7]),'omega_prior_rad_s':u['prior_state'][7],'omega_after_rad_s':u['posterior_state'][7],'prior_omega_variance_rad2_s2':P[7,7],'posterior_omega_variance_rad2_s2':Po[7,7],'prior_theta_omega_covariance_rad2_s':P[6,7],'normalized_innovation_squared':float(e@np.linalg.solve(S,e)),'prior_state':u['prior_state'],'posterior_state':u['posterior_state'],'effective_process_Q_angular':np.array(u['process_Q']).reshape(11,11)[6:8,6:8].tolist(),'dt_s':u['dt_s']})
  clamps.extend({'variant':v,'control_ns':ns,'bar':z['model_lightbar'],'clamp_residual_rad_s':z['omega_clamp_residual_rad_s']}for z in bars if abs(z['omega_clamp_residual_rad_s'])>1e-10)
  if us:max_sum_err=max(max_sum_err,abs(sum(x['omega_correction_rad_s']for x in bars)-(commit['omega_after']-commit['omega_before'])))
  row['variants'][v]={'commit':commit,'selected_trial_updates':bars,'selected_attempts':[{'id':x['lightbar_id'],'innovation_px':x['innovation_px'],'upper_residual_norm_px':math.hypot(*x['innovation_px'][:2]),'lower_residual_norm_px':math.hypot(*x['innovation_px'][2:]),'measurement_px':x.get('measurement_px')}for x in aa],'association_candidates':associations[v][ns],'update_sum_verified':not us or abs(sum(x['omega_correction_rad_s']for x in bars)-(commit['omega_after']-commit['omega_before']))<1e-10}
 bu=row['variants']['t2']['selected_trial_updates'];cu=row['variants']['candidate']['selected_trial_updates']
 if [u['model_lightbar']for u in bu]==[u['model_lightbar']for u in cu]:
  for a,z in zip(bu,cu):
   ka=np.array(a['omega_gain_rad_s_per_px']);kz=np.array(z['omega_gain_rad_s_per_px']);ea=np.array(a['innovation_px']);ez=np.array(z['innovation_px']);gain=float((kz-ka)@ea);innov=float(kz@(ez-ea));actual=z['raw_gain_omega_correction_rad_s']-a['raw_gain_omega_correction_rad_s'];max_algebra_err=max(max_algebra_err,abs(gain+innov-actual))
   row['aligned_update_delta_decomposition'].append({'model_lightbar':a['model_lightbar'],'raw_gain_delta_candidate_minus_t2_rad_s':actual,'actual_delta_candidate_minus_t2_rad_s':z['omega_correction_rad_s']-a['omega_correction_rad_s'],'clamp_residual_difference_rad_s':z['omega_clamp_residual_rad_s']-a['omega_clamp_residual_rad_s'],'gain_difference_times_baseline_innovation_rad_s':gain,'candidate_gain_times_innovation_difference_rad_s':innov,'qualifier':'Exact algebra on matching model-bar/update order; not an intervention separating gain from prior-state changes; full pixel correspondence strongest for a single complete observed armor'})
 if ns in focused:out.append(row)
 allrows.append({'control_ns':ns,'exposure_ns':frame['exposure_ns'],'true_omega_rad_s':gt['omega_rad_s'],'t2_omega_before':b['omega_before'],'t2_omega_after':b['omega_after'],'candidate_omega_before':c['omega_before'],'candidate_omega_after':c['omega_after'],'t2_consistent':b['correction_consistent'],'candidate_consistent':c['correction_consistent'],'t2_basis':b['basis_epoch'],'candidate_basis':c['basis_epoch'],'t2_selected':b['selected'],'candidate_selected':c['selected']})
summary={'status':'QUALIFIED_FIXED_TRACE_FAILURE_DIAGNOSIS_NO_NEW_REPAIR','first_continuous_difference_s':.06,'first_anchor_only_difference_s':1.03,'first_candidate_pool_count_difference_s':1.2,'first_actual_assigned_model_bar_set_difference_s':2.48,'first_candidate_basis_rebuild_s':3.0,'max_selected_gain_update_sum_error':max_sum_err,'max_algebraic_difference_split_error':max_algebra_err,'clamped_updates':clamps,'max_sum_verification_pass':max_sum_err<1e-10,'focused_controls_s':[x['control_ns']/1e9 for x in out],'key_causal_limits':['Temporal order is identified, not a complete controlled intervention proving which model component is necessary/sufficient.','Changing Q increases gain on innovations that can already have the wrong physical sign; it does not identify/reject a phase-ambiguous measurement.','Trial indices and model bar ids are not physical GT plate labels. No GT enters actor.'],'files':{str(p):hashlib.sha256(p.read_bytes()).hexdigest()for p in[I/'replay/events.jsonl',R/'replay/events.jsonl',R/'RESULT.json',Path(__file__)]}}
(R/'FOCUSED_GAIN_ROWS.json').open('x').write(json.dumps(out,indent=2)+'\n');(R/'ALL_OMEGA_TIMELINE.json').open('x').write(json.dumps(allrows,indent=2)+'\n');(R/'ANALYSIS.json').open('x').write(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
for row in out:
 if row['control_ns']in[2340000000,2480000000,3000000000]:
  print('CONTROL',row['control_ns']/1e9,'truth',row['offline_true_omega_rad_s'],'observed_armors',row['observed_complete_armors'])
  for v,data in row['variants'].items():
   print(v,'commit',data['commit']['omega_before'],data['commit']['omega_after'],'consistent',data['commit']['correction_consistent'])
   for u in data['selected_trial_updates']:print('bar',u['model_lightbar'],'dt',u['dt_s'],'Pww',u['prior_omega_variance_rad2_s2'],'K',u['omega_gain_rad_s_per_px'],'innovation',u['innovation_px'],'contribution',u['omega_correction_rad_s'],'NIS',u['normalized_innovation_squared'])
  print('split',row['aligned_update_delta_decomposition'])
