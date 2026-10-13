from pathlib import Path
import csv,json,math,statistics,hashlib,collections
R=Path(__file__).resolve().parent;I=R/'inputs';read=lambda n:list(csv.DictReader(open(I/n)));out={'commit':'c1b989beff436a71d9839b0413fa7aaf5e4c513b','clock_scope':'Receipt/decoded-arrival monotonic, not sensor exposure or motor actuation timestamps','files':{},'camera':{},'motor':{}}
for p in I.iterdir():
 b=p.read_bytes();out['files'][p.name]={'bytes':len(b),'sha256':hashlib.sha256(b).hexdigest(),'git_blob_sha1':hashlib.sha1(b'blob '+str(len(b)).encode()+b'\0'+b).hexdigest()}
def timing(t):
 dt=sorted(b-a for a,b in zip(t,t[1:]));return {'rows':len(t),'span_s':t[-1]-t[0],'average_arrivals_per_s':(len(t)-1)/(t[-1]-t[0]),'interval_median_s':statistics.median(dt),'interval_p95_s':dt[int((len(dt)-1)*.95)],'max_gap_s':max(dt)}
for name in ['positive','negative']:
 rows=read('camera_'+name+'.csv');out['camera'][name]=timing([float(x['arrival_monotonic_s'])for x in rows]);out['camera'][name].update(valid=sum(int(x['valid'])for x in rows),reference_generations=len(set(x['reference_id']for x in rows)))
m=read('motors_positive.csv');probe=json.load(open(I/'probe_positive.json'))
for step in probe['steps']:
 axis=step['axis'];id='1'if axis=='yaw'else'2'; allrows=[r for r in m if r['kind']=='motor'and r['motor_id']==id];rows=[r for r in allrows if step['start_monotonic_s']<=float(r['monotonic_s'])<=step['end_monotonic_s']];t=[float(x['monotonic_s'])for x in rows];d=timing(t);delta=[float(x['angle_rad'])-step['baseline_angle']for x in rows];d.update(recorded_goal_deg=10,independent_final_deg=math.degrees(delta[-1]),independent_max_deg=math.degrees(max(delta)),source_final_deg=math.degrees(step['end_encoder_delta_rad']),source_endpoint_error_deg=10-math.degrees(step['end_encoder_delta_rad']),online=sum(x['online']=='True'for x in rows),max_logged_velocity_rad_s=max(abs(float(x['velocity_rad_s']))for x in rows))
 assert abs(delta[-1]-step['end_encoder_delta_rad'])<1e-12
 d['all_capture_timing']=timing([float(x['monotonic_s'])for x in allrows]);d['large_gaps']=[{'from_s':float(a['monotonic_s']),'to_s':float(b['monotonic_s'])}for a,b in zip(allrows,allrows[1:])if float(b['monotonic_s'])-float(a['monotonic_s'])>.1]
 out['motor'][axis]=d
out['limits']=['This is a bounded isolated camera-gimbal motor probe, not a calibrated sentry dynamic transfer model.','Motor endpoint error and receipt rate are directly recomputed, no latency/exposure fit is accepted.','Both camera/image-encoder fit reports reject calibration; apparent 0.11s is not a validated delay.','22.41MB follow CSV inaccessible through raw fetch and blob transport; metadata only, not analyzed.','No hardware operation, algorithm replay, detector inference or scene parameter change.']
(R/'RESULT.json').write_text(json.dumps(out,indent=2)+'\n');print(json.dumps({k:v for k,v in out.items()if k!='files'},indent=2))
