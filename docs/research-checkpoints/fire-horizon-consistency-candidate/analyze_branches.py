from pathlib import Path
import json,math,hashlib,collections,statistics
r=Path(__file__).resolve().parent; w=r.parent
inp=w/'autoaim-t2-stage1-analysis/postformal-diagnosis/RECORDED_PATH_CLEARANCE.json'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def angle(c,p):
 a=(-c[0],-c[1]);b=(p[0]-c[0],p[1]-c[1]);return math.atan2(a[0]*b[1]-a[1]*b[0],a[0]*b[0]+a[1]*b[1])
out={'scope':'All recorded first-life T2 launches from the two prespecified diagnostic cases; no sample exclusion. Offline physical labels explain original runs, not counterfactual candidate scoring.','time_semantics':'final_fly_time is the pre-intercept fixed-point iteration time; it is not final adopted time when intercept_used is true. Last iteration points use time_in, not time_out.','inputs':{str(inp.relative_to(w)):sha(inp)},'rows':[]}
for row in json.loads(inp.read_text())['rows']:
 if row['role']!='t2_trusted_prior':continue
 p=r/'trace'/row['case']/'events.jsonl';out['inputs'][str(p.relative_to(w))]=sha(p)
 ev={x['control_ns']:x for l in p.open() if l.startswith('{') and (x:=json.loads(l)).get('event')=='fire_horizon'}
 shots=[];counts=collections.Counter()
 for s in row['shots']:
  t=ev[round(s['decision_s']*1e9)];it=t['iterations'][-1];branch='boundary' if t['boundary'] else 'degraded' if t['degraded'] else 'direct';counts[(s['reason'],branch,len(t['input_points']))]+=1
  shots.append({'uid':s['uid'],'decision_s':s['decision_s'],'reason':s['reason'],'branch':branch,'point_count':len(t['input_points']),'selected':t['selected'],'last_idx_before':t['last_idx_before'],'intercept_used':t['intercept_used'],'omega':t['omega'],'initial_fly_time':t['initial_fly_time'],'pre_intercept_iteration_fly_time':t['final_fly_time'],'iteration_time_delta_ms':1000*(t['final_fly_time']-t['initial_fly_time']),'last_iteration_time_in':it['time_in'],'pre_aim_offset':t['pre_aim_offset'],'initial_body_angles_deg':[math.degrees(angle(t['selection_center'],a['position'])) for a in t['selection_points']],'last_iteration_body_angles_deg':[math.degrees(angle(it['center'],a['position'])) for a in it['points']],'model_nearest_center_to_attack_m':min(math.dist(a['position'],t['attack']) for a in it['points']),'input_center':t['input_center'],'attack':t['attack'],'center':t['center'],'recorded_command_axis_min_physical_armor_gap_m':s['decision_command_axis_conditional_segment_minimum']['gap_m'],'actual_recorded_min_physical_armor_gap_m':s['actual_recorded_segment_minimum']['gap_m']})
 out['rows'].append({'case':row['case'],'counts':[{'reason':k[0],'branch':k[1],'points':k[2],'n':v} for k,v in sorted(counts.items())],'shots':shots})
out['script_sha256']=sha(Path(__file__))
(r/'BRANCH_DIAGNOSIS.json').write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps([{k:v for k,v in row.items() if k!='shots'} for row in out['rows']],indent=2))
