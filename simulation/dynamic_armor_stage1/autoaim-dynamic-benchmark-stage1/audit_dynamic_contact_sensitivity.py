"""Flag threshold-sensitive recorded contacts; never relabel hits or alter the judge.

The case-specific bounds compare the retained endpoint interpolation with a
continuous smooth trajectory at a common near-face sample. They do not establish
continuous contact existence for arbitrary grazing/edge trajectories.
"""
import argparse,gzip,json,math,pathlib,hashlib

def audit(episode,bounds_path):
 episode=pathlib.Path(episode);bounds_path=pathlib.Path(bounds_path)
 case=json.loads((episode/'case.json').read_text());bounds=json.loads(bounds_path.read_text());bound_id=case['pair_id'].removesuffix('_native_qualification') if case.get('qualification_only') else case['pair_id'];row=next(x for x in bounds['rows'] if x['pair_id']==bound_id);B=row['total_relative_normal_speed_bound_m_s']
 def read(name):
  with gzip.open(episode/(name+'.json.gz'),'rt') as f:return json.load(f)
 launch_rows=read('launches');launch={x['uid']:x for x in launch_rows}
 if len(launch)!=len(launch_rows) or not math.isfinite(B) or B<0:raise ValueError('Invalid UID or error-bound metadata')
 records=[];maximum_speed=0
 for c in read('contacts'):
  if '__armor_' not in c['geom']:continue
  l=launch[c['projectile']];flight=c['sim_time']-l['time_s']
  if not 0<=flight<=3.0+1e-8:raise ValueError('Unexpected projectile lifetime')
  initial=l['launch_velocity_world_mps'];actual=math.sqrt(sum((v-9.81*flight if i==2 else v)**2 for i,v in enumerate(initial)));conservative=math.sqrt(sum(v*v for v in initial))+9.81*flight;maximum_speed=max(maximum_speed,conservative)
  if conservative>row['projectile_speed_required_upper_bound_m_s']:raise ValueError('Registered velocity-bound assumption failed; preserve and re-audit, never silently raise bound')
  speed=c['normal_speed']
  if not all(math.isfinite(v) for v in [speed,actual,conservative]):raise ValueError('Nonfinite contact or projectile velocity')
  records.append({'uid':c['projectile'],'geom':c['geom'],'contact_time_s':c['sim_time'],'normal_speed_m_s':speed,'normal_speed_error_bound_m_s':B,'threshold_m_s':12.0,'threshold_sensitive':abs(speed-12.0)<=B,'recorded_damage_applied':c['damage_applied'],'projectile_speed_actual_m_s':actual,'projectile_speed_conservative_upper_m_s':conservative})
 return {'case_id':case['pair_id'],'variant':episode.name,'bounds_sha256':hashlib.sha256(bounds_path.read_bytes()).hexdigest(),'registered_case_speed_error_bound_m_s':B,'armor_contact_count':len(records),'threshold_sensitive_contacts':sum(x['threshold_sensitive'] for x in records),'maximum_projectile_conservative_speed_m_s':maximum_speed,'records':records,'limits':'Discrete simulator scores are unchanged. This bound does not establish continuous contact existence for general grazing/edge contacts.'}
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('episode',type=pathlib.Path);p.add_argument('--bounds',type=pathlib.Path,required=True);a=p.parse_args();print(json.dumps(audit(a.episode,a.bounds),indent=2,allow_nan=False))
