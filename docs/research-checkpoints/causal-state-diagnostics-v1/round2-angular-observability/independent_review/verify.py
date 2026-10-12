from pathlib import Path
import json,hashlib,collections,math
R=Path('autoaim-ekf-angular-observability-v1');O=Path('autoaim-ekf-angular-independent-review-v1');sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();read=lambda p:[json.loads(x)for x in Path(p).read_text().splitlines()if x.startswith('{')]
src=(R/'source/module/tracker/model/robot.cpp').read_text();base=Path('autoaim-causal-state-diagnostics-v1/source/module/tracker/model/robot.cpp').read_text();out=[];depth=0
for line in src.splitlines(True):
 if depth:
  if line.lstrip().startswith(('#if ','#ifdef ','#ifndef ')):depth+=1
  if line.lstrip().startswith('#endif'):depth-=1
  continue
 if line.strip()=='#ifdef RMCS_EKF_INNOVATION_TRACE':depth=1;continue
 out.append(line)
assert ''.join(out).split()==base.split()
m=json.loads((R/'BUILD_MANIFEST.json').read_text())
for p,h in m['files'].items():assert sha(p)==h,p
actual=(R/'replay/responses.jsonl').read_bytes();expected=Path('autoaim-covariance-symmetry-fix-v1/replay_baseline/responses.jsonl').read_bytes();assert actual==expected
responses=read(R/'replay/responses.jsonl');assert len(responses)==2501 and all(len(x)==21 and x['inference_calls']==0 and not x['detector_executed']for x in responses)
es=read(R/'replay/events.jsonl');groups=collections.defaultdict(list)
for x in es:
 if x['event']=='ekf_measurement_update':groups[(x['control_ns'],x['instance_epoch'],x['trial_index'])].append(x)
cs=[x for x in es if x['event']=='model_correction_commit'];rows=json.loads((R/'GAIN_ROWS.json').read_text());assert len(cs)==len(rows)==605
maxerr=0.;n=0
for c,r in zip(cs,rows):
 assert c['control_ns']==r['control_ns'] and c['instance_epoch']==r['instance_epoch']and c['selected']==r['selected'];us=groups[(c['control_ns'],c['instance_epoch'],c['selected'])];assert len(us)==r['selected_accepted_bars'];delta=0.
 for u,g in zip(us,r['updates']):
  assert all(u['H'][row*11+7]==0 for row in range(4));v=sum(u['K'][7*4+j]*u['innovation_px'][j]for j in range(4));observed=u['posterior_state'][7]-u['prior_state'][7];maxerr=max(maxerr,abs(v-observed));assert abs(v-observed)<=1e-12;assert abs(g['omega_correction_rad_s']-v)<=1e-12;assert g['omega_gain_rad_s_per_px']==u['K'][28:32];assert g['innovation_px']==u['innovation_px'];delta+=observed;n+=1
 assert abs(delta-(c['omega_after']-c['omega_before']))<1e-10
assert n==1584
result={'status':'PASS_BOUNDED_DIAGNOSTIC_OUTPUT_AND_SELECTED_GAIN','source_default_off_tokens_equal':True,'responses':2501,'native_fields':21,'stdout_byte_exact_numeric_baseline':True,'detector_calls':0,'commits':len(cs),'selected_bar_updates':n,'direct_H_omega_zero':True,'max_gain_innovation_vs_delta_error':maxerr,'selected_trial_only':True,'GT_actor_input':False,'calibrated_noise_or_Q_units_established':False,'global_observability_proven':False}
(O/'AUDIT.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
