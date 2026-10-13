"""Read-only summary of one pinned CSV. Does not import ROS or command hardware."""
import argparse,csv,hashlib,json,math,statistics
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('csv_file',type=Path);a=p.parse_args();b=a.csv_file.read_bytes();git=hashlib.sha1(b'blob '+str(len(b)).encode()+b'\0'+b).hexdigest()
if git!='20503f7cce412ada5441d367e21417ca88270496':raise SystemExit('Input Git blob identity differs; stop, do not mix capture versions.')
rows=list(csv.DictReader(b.decode().splitlines()));t=[float(r['receipt_monotonic_s'])for r in rows];d=[y-x for x,y in zip(t,t[1:])];finite=lambda values:[float(x)for x in values if x and math.isfinite(float(x))]
def stats(v):
 v=sorted(v)
 return {'n':len(v),'min':v[0],'median':statistics.median(v),'p95':v[int((len(v)-1)*.95)],'max':v[-1]}if v else {'n':0}
def yes(x):return x.lower()in('true','1')
out={'git_blob':git,'sha256':hashlib.sha256(b).hexdigest(),'bytes':len(b),'rows':len(rows),'receipt_span_s':t[-1]-t[0],'average_logging_rate_hz':(len(t)-1)/(t[-1]-t[0]),'receipt_intervals_s':stats(d),'nonpositive_intervals':sum(x<=0 for x in d),'wall_start_s':rows[0]['wall_time_s'],'wall_end_s':rows[-1]['wall_time_s'],'flags':{},'ages_s':{},'scope':'Logging and receipt ages, not exposure-to-actuation latency or hit rate'}
for k in ['enabled','active','tracking','fire','control','shoot_request']:out['flags'][k]=dict(__import__('collections').Counter(r[k]for r in rows))
for k in ['state_age_s','imu_age_s','command_age_s','vision_age_s']:out['ages_s'][k]=stats(finite(r[k]for r in rows))
for axis in ['yaw','pitch']:
 errors=[math.atan2(math.sin(float(r['ref_'+axis])-float(r[axis])),math.cos(float(r['ref_'+axis])-float(r[axis])))for r in rows if yes(r['active'])]
 out[axis+'_active_error_rad']={'n':len(errors),'absolute':stats([abs(x)for x in errors]),'rmse':math.sqrt(sum(x*x for x in errors)/len(errors))if errors else None}
print(json.dumps(out,indent=2))
