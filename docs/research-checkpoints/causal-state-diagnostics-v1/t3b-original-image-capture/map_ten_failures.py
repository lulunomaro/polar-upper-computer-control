"""Offline log join only. Reads no images, executes no actor, and changes no policy."""
from pathlib import Path
import hashlib,json,collections,math
R=Path(__file__).resolve().parent;W=R.parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def need(ok,msg):
 if not ok:raise RuntimeError(msg)
result=json.loads((R/'RESULT.json').read_text());need(result['status']=='PASS_ALL_2501_X_21_TYPED_EXACT','Cannot attribute a non-equivalent replay')
trace=R/'capture/events.jsonl';old=W/'t3b-postformal-diagnosis-v1/replay_retry1/events.jsonl';badfile=W/'autoaim-independent-causal-review-v1/TEN_COUNTEREXAMPLES.json'
read=lambda p:[json.loads(l)for l in p.open()if l.startswith('{')]
events=read(trace);prior=read(old);fire=[r for r in events if r['event']=='fire_horizon'];oldfire=[r for r in prior if r['event']=='fire_horizon']
need(fire==oldfire,'Fire model/selection trace differs from original qualified trace')
frames={r['exposure_ns']:r for r in events if r['event']=='tracker_frame'};bycontrol=collections.defaultdict(list)
for r in events:bycontrol[r['control_ns']].append(r)
fire_bycontrol={r['control_ns']:r for r in fire}
bad=json.loads(badfile.read_text());rows=[]

def endpoint(feature):
 f=frames[feature['model_ns']];need(f['model_timestamp_ns']==feature['model_ns'],'Exposure/model time mismatch')
 need(f['rotation_speed']==feature['omega'] and f['model_id']==feature['genre'],'Saved shot feature does not match frame')
 groups=bycontrol[f['control_ns']]
 commits=[r for r in groups if r['event']=='model_correction_commit' and r['genre']==feature['genre'] and r['omega_after']==feature['omega']]
 need(len(commits)==1,'Ambiguous or unavailable committed model identity')
 c=commits[0];identity=lambda r:r.get('instance_epoch')==c['instance_epoch']
 predicts=[r for r in groups if r['event']=='model_prediction'and identity(r)]
 need(len(predicts)==1,'Ambiguous prediction')
 p=predicts[0]
 candidates=[r for r in groups if r['event']=='model_association_candidate'and identity(r)]
 chosen=[r for r in candidates if r['selected']]
 need(len(chosen)==1 and chosen[0]['candidate']==c['selected'],'Selected association disagrees with commit')
 trials=[r for r in groups if r['event']=='model_correction_trial'and identity(r)]
 match=[r for r in trials if r['selected']==c['selected']]
 need(len(match)==1 and match[0]['omega_after']==c['omega_after'] and match[0]['theta_after']==c['theta_after'] and match[0]['basis_epoch']==c['basis_epoch'],'Selected trial differs from whole committed state')
 need(p['omega_after']==c['omega_before'],'Prediction/correction boundary mismatch')
 return {'exposure_ns':f['exposure_ns'],'observed_control_ns':f['control_ns'],'genre':f['model_id'],'instance_epoch':c['instance_epoch'],'basis_epoch':c['basis_epoch'],'commit_counter':c['commits'],'model_count':feature['count'],'prediction':p,'commit':c,'selected_candidate':chosen[0],'candidates':candidates,'trials':trials,'measured_armors2d':f['armors2d'],'measured_armors3d':f['armors3d'],'source_associations':f['associations']}
for b in bad['counterexamples']:
 a=endpoint(b['previous_observed_model']);c=endpoint(b['current_observed_model']);dt=(c['exposure_ns']-a['exposure_ns'])/1e9
 p=c['prediction'];co=c['commit'];before=a['commit']['omega_after'];after=co['omega_after']
 gap=p['omega_before']-before;pred=p['omega_after']-p['omega_before'];correction=co['omega_after']-co['omega_before']
 need(abs(after-before-gap-pred-correction)<1e-12,'Rate delta decomposition failed')
 need((after-before)/dt==b['estimated_acceleration_rad_s2'],'Not the original failed alpha candidate')
 shot=fire_bycontrol[round(b['decision_s']*1e9)];need(shot['model_ns']==c['exposure_ns'],'Wrong shot-to-model join')
 need(shot['omega']==after,'Shot omega mismatch')
 ar=lambda x:sorted({v['model_lightbar']for v in x['selected_candidate']['assigned_lightbars']if v['accepted']})
 row={'uid':b['uid'],'decision_s':b['decision_s'],'generation_or_basis_changed':(a['instance_epoch'],a['basis_epoch'])!=(c['instance_epoch'],c['basis_epoch']),'consecutive_commits':c['commit_counter']==a['commit_counter']+1,'interval_s':dt,'unexplained_between_frame_rate_delta':gap,'CV_prediction_rate_delta':pred,'committed_correction_rate_delta':correction,'original_estimated_acceleration_rad_s2':b['estimated_acceleration_rad_s2'],'correction_delta_over_interval_rad_s2':correction/dt,'selected_alternative_trial_current':co['selected']!=0,'selected_alternative_trial_previous':a['commit']['selected']!=0,'anchor_change':a['selected_candidate']['anchor']!=c['selected_candidate']['anchor'],'accepted_model_bar_set_change':ar(a)!=ar(c),'accepted_model_bars_previous':ar(a),'accepted_model_bars_current':ar(c),'theta_correction_deg':math.degrees(math.remainder(co['theta_after']-co['theta_before'],2*math.pi)),'offline_eval_true_previous_alpha_rad_s2':b['offline_true_average_acceleration_previous_interval_rad_s2'],'offline_eval_estimator_error_slope_rad_s2':b['offline_rate_estimation_error_slope_rad_s2'],'offline_eval_phase_error_before_deg':b['original_phase_error_deg'],'offline_eval_phase_error_after_failed_candidate_deg':b['candidate_phase_error_deg'],'shot_fire_selection_model_index':shot['selected'],'previous':a,'current':c}
 rows.append(row)
summary={'status':'QUALIFIED_SAME_TRAJECTORY_LOG_JOIN_NOT_AN_ALGORITHM_FIX','all_native_response_fields_exact':21,'all_original_requests_exact':2501,'all_original_fire_model_records_exact':len(fire),'denominator':bad['denominator'],'mapped_failed_shots':len(rows),'generation_or_basis_change_count':sum(r['generation_or_basis_changed']for r in rows),'consecutive_commit_count':sum(r['consecutive_commits']for r in rows),'selected_nonzero_current_count':sum(r['selected_alternative_trial_current']for r in rows),'selected_nonzero_previous_count':sum(r['selected_alternative_trial_previous']for r in rows),'anchor_change_count':sum(r['anchor_change']for r in rows),'accepted_bar_set_change_count':sum(r['accepted_model_bar_set_change']for r in rows),'max_abs_unexplained_rate_delta':max(abs(r['unexplained_between_frame_rate_delta'])for r in rows),'max_abs_prediction_rate_delta':max(abs(r['CV_prediction_rate_delta'])for r in rows),'correction_only_explains_all_ten_estimated_slopes':all(r['unexplained_between_frame_rate_delta']==0 and r['CV_prediction_rate_delta']==0 and r['correction_delta_over_interval_rad_s2']==r['original_estimated_acceleration_rad_s2']for r in rows),'identity_pairs':sorted({(r['current']['instance_epoch'],r['current']['basis_epoch'])for r in rows}),'conclusion':'For these ten failures, posterior omega finite differences are exactly the current committed measurement-correction jump divided by dt. No generation/basis boundary or alternate-trial takeover occurred between either pair. They are not independently observed physical acceleration.','limits':['This excludes only the observed ten pair-local lifecycle/alternate-choice mechanisms, not historical wrong association or accumulated filter lag.','Model bar/anchor changes describe assignments and visibility, not verified physical plate correctness.','Correction delta combines measurements, prior/model error, calibration/geometry and EKF gain; these logs cannot separate random image noise from lag or physical identity errors.','Ground truth appears only in copied offline evaluation fields after all actor outputs, never in inference or association.','No forecast, gate, shot, hit denominator or original controller output was changed. All 56 shots remain, 51 phase-decomposable and five unavailable.'],'files':{str(p.relative_to(W)):sha(p)for p in[trace,old,badfile,R/'RESULT.json',Path(__file__)]}}
(R/'TEN_FAILURE_CAUSAL_JOIN.json').open('x').write(json.dumps({'summary':summary,'counterexamples':rows},indent=2)+'\n');print(json.dumps(summary,indent=2))
for r in rows:print(r['uid'],'alpha=',round(r['original_estimated_acceleration_rad_s2'],4),'dw_correction=',round(r['committed_correction_rate_delta'],5),'anchor',r['previous']['selected_candidate']['anchor'],'->',r['current']['selected_candidate']['anchor'],'bars',r['accepted_model_bars_previous'],'->',r['accepted_model_bars_current'])
