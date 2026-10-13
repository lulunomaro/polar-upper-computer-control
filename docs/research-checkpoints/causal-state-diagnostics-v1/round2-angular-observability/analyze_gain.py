from pathlib import Path
import json,math,collections,statistics,hashlib,sys
import numpy as np
R=Path(__file__).resolve().parent;W=R.parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
result=json.loads((R/'RESULT.json').read_text())
if result['status']!='PASS_2501_X_21_BYTE_EXACT_NUMERIC_BASELINE':raise RuntimeError('Unqualified diagnostic')
events=[json.loads(l)for l in(R/'replay/events.jsonl').open()if l.startswith('{')]
frames={x['control_ns']:x for x in events if x['event']=='tracker_frame'};fires={x['control_ns']:x for x in events if x['event']=='fire_horizon'}
updates=collections.defaultdict(list);attempts=collections.Counter();commits=[]
for x in events:
 if x['event']=='ekf_measurement_update':updates[(x['control_ns'],x['instance_epoch'],x['trial_index'])].append(x)
 elif x['event']=='ekf_observation_attempt':attempts[(x['control_ns'],x['instance_epoch'],x['trial_index'])]+=1
 elif x['event']=='model_correction_commit':commits.append(x)
def stats(vals):
 a=sorted(v for v in vals if v is not None and math.isfinite(v))
 if not a:return {'n':0}
 return {'n':len(a),'min':a[0],'median':statistics.median(a),'p95':a[min(len(a)-1,math.ceil(.95*len(a))-1)],'max':a[-1],'rmse':math.sqrt(sum(x*x for x in a)/len(a))}
# GT loaded only after actor equivalence; used only in evaluator rows below.
sys.path.insert(0,str(W/'autoaim-t2-stage1-regression/runtime'))
from dynamic_revision.motion import motion_spec,sample_at_ns
casefile=W/'autoaim-t3b-stage1-regression/formal_results/dynamic_stage1_03_sine_reversing_3.5m_s131071/case.json';truth=motion_spec(json.loads(casefile.read_text()))
rows=[];upstats=[];hist=collections.defaultdict(list);identities=set();missing=[];sum_errors=[]
for c in commits:
 k=(c['control_ns'],c['instance_epoch'],c['selected']);us=updates[k];frame=frames[c['control_ns']];exposure=frame['exposure_ns'];token=(c['instance_epoch'],c['basis_epoch']);identities.add(token)
 if not us:missing.append({'control_ns':c['control_ns'],'reason':c['reason'],'accepted':c['accepted']});continue
 sumw=0.;sum_theta=0.;group=[]
 for u in us:
  H=np.array(u['H']).reshape(4,11);K=np.array(u['K']).reshape(11,4);P=np.array(u['prior_P']).reshape(11,11);Po=np.array(u['posterior_P']).reshape(11,11);S=np.array(u['S']).reshape(4,4);Rnoise=np.array(u['R']).reshape(4,4);e=np.array(u['innovation_px']);prior=np.array(u['prior_state']);post=np.array(u['posterior_state']);delta=K@e
  if np.any(H[:,7]!=0):raise RuntimeError('Unexpected direct angular rate measurement')
  err=abs((post[7]-prior[7])-delta[7]);sum_errors.append(err);sumw+=post[7]-prior[7];sum_theta+=math.remainder(post[6]-prior[6],2*math.pi)
  v={'lightbar_id':u['lightbar_id'],'innovation_px':u['innovation_px'],'omega_gain_rad_s_per_px':K[7].tolist(),'theta_gain_rad_per_px':K[6].tolist(),'omega_correction_rad_s':float(delta[7]),'theta_correction_rad':float(delta[6]),'omega_prior_variance_rad2_s2':float(P[7,7]),'omega_posterior_variance_rad2_s2':float(Po[7,7]),'omega_variance_remaining_fraction':float(Po[7,7]/P[7,7]),'normalized_innovation_squared':float(e@np.linalg.solve(S,e)),'measurement_residual_l2_px':float(np.linalg.norm(e)),'omega_gain_l2_rad_s_per_px':float(np.linalg.norm(K[7])),'theta_omega_prior_cross_covariance':float(P[6,7])};group.append(v);upstats.append(v)
  hist[token].append((exposure,H,Rnoise))
 expected=c['omega_after']-c['omega_before']
 if abs(sumw-expected)>1e-10:raise RuntimeError('Selected update sum does not match actual committed omega')
 horizon=None;fire=fires.get(c['control_ns'])
 if fire:horizon=fire['increment']+(fire['iterations'][-1]['time_out']if fire['iterations']else fire['final_fly_time'])
 observable={}
 if horizon is not None:
  hist[token]=[(ns,H,Rn)for ns,H,Rn in hist[token]if 0<=(exposure-ns)/1e9<=horizon]
  mats=[]
  for ns,H,Rn in hist[token]:
   F=np.eye(11);dt=(ns-exposure)/1e9
   for a,b in[(0,3),(1,4),(2,5),(6,7)]:F[a,b]=dt
   mats.append(np.linalg.solve(np.linalg.cholesky(Rn),H@F))
  J=np.vstack(mats);w=J[:,7];nuis=np.delete(J,7,axis=1);scales=np.linalg.norm(nuis,axis=0);nuis=nuis[:,scales>0]/scales[scales>0]
  projection=nuis@np.linalg.lstsq(nuis,w,rcond=None)[0];res=w-projection;info=float(res@res);ratio=math.sqrt(info/float(w@w))if float(w@w)>0 else 0
  observable={'history_horizon_s':horizon,'distinct_measurement_times':len(set(t for t,_,_ in hist[token])),'assumed_independent_pixel_rows':int(J.shape[0]),'omega_information_after_eliminating_other_10_states':info,'omega_column_orthogonal_fraction':ratio,'measurement_only_local_omega_std_rad_s':1/math.sqrt(info)if info>1e-24 else None,'qualifier':'Local linearized historical sensitivity under current diagonal pixel R; not a calibrated uncertainty or physical label oracle'}
 P0=np.array(us[0]['prior_P']).reshape(11,11);P1=np.array(us[-1]['posterior_P']).reshape(11,11);dt=us[0]['dt_s'];gt=sample_at_ns(truth,exposure)if c['genre']==4 else None;oldgt=sample_at_ns(truth,exposure-round(dt*1e9))if gt else None
 rows.append({'control_ns':c['control_ns'],'exposure_ns':exposure,'genre':c['genre'],'instance_epoch':c['instance_epoch'],'basis_epoch':c['basis_epoch'],'selected':c['selected'],'candidate_count':c['candidate_count'],'accepted':c['accepted'],'reason':c['reason'],'dt_s':dt,'selected_attempted_bars':attempts[k],'selected_accepted_bars':len(us),'selected_model_armor_count':len({u['lightbar_id']//2 for u in us}),'omega_prior_rad_s':c['omega_before'],'omega_posterior_rad_s':c['omega_after'],'omega_committed_change_rad_s':sumw,'theta_committed_change_rad':math.remainder(c['theta_after']-c['theta_before'],2*math.pi),'omega_prior_std_rad_s':math.sqrt(max(P0[7,7],0)),'omega_posterior_std_rad_s':math.sqrt(max(P1[7,7],0)),'observation_geometry':observable,'updates':group,'offline_truth_omega_rad_s':gt['omega_rad_s']if gt else None,'offline_truth_omega_change_rad_s':gt['omega_rad_s']-oldgt['omega_rad_s']if gt else None,'offline_posterior_omega_error_rad_s':c['omega_after']-gt['omega_rad_s']if gt else None})
scored=[r for r in rows if r['offline_posterior_omega_error_rad_s']is not None]
summary={'status':'READ_ONLY_SELECTED_GAIN_OBSERVABILITY_DIAGNOSIS','commits_total':len(commits),'commits_with_update_details':len(rows),'missing_or_reinitialized_commits':missing,'selected_updates':len(upstats),'direct_H_omega_column_all_zero':True,'max_gain_times_innovation_vs_actual_omega_change_error':max(sum_errors),'committed_update_sum_verified':True,'measurement_dt_s':stats([r['dt_s']for r in rows]),'per_lightbar_NIS':stats([u['normalized_innovation_squared']for u in upstats]),'per_lightbar_residual_l2_px':stats([u['measurement_residual_l2_px']for u in upstats]),'omega_gain_l2_rad_s_per_px':stats([u['omega_gain_l2_rad_s_per_px']for u in upstats]),'omega_variance_remaining_fraction_per_bar':stats([u['omega_variance_remaining_fraction']for u in upstats]),'posterior_omega_std_rad_s':stats([r['omega_posterior_std_rad_s']for r in scored]),'offline_abs_omega_error_rad_s':stats([abs(r['offline_posterior_omega_error_rad_s'])for r in scored]),'offline_rate_sign_disagreement_count':sum(r['omega_posterior_rad_s']*r['offline_truth_omega_rad_s']<0 for r in scored),'model_armor_count_histogram':dict(collections.Counter(r['selected_model_armor_count']for r in rows)),'historical_local_measurement_only_omega_std_rad_s':stats([r['observation_geometry'].get('measurement_only_local_omega_std_rad_s')for r in rows]),'orthogonal_omega_column_fraction':stats([r['observation_geometry'].get('omega_column_orthogonal_fraction')for r in rows]),'interpretation_limits':['No direct angular-rate sensor; omega is inferred through temporal geometry and prior cross-covariance.','Posterior correction combines measurement error, association/phase ambiguity and model mismatch. Logged gain does not alone identify random sensor noise.','Finite-history information uses the current local linearization and assumed independent pixel R. It is a diagnostic, not a statistical calibration result.','Original gyro is own-state sensor, not target angular velocity truth. No GT enters model.'],'files':{str(p.relative_to(W)):sha(p)for p in[R/'replay/events.jsonl',R/'RESULT.json',casefile,Path(__file__)]}}
(R/'GAIN_ROWS.json').open('x').write(json.dumps(rows,indent=2)+'\n');(R/'ANALYSIS.json').open('x').write(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
