from pathlib import Path
import json,hashlib,subprocess,os
R=Path(__file__).resolve().parent;W=R.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
m=json.loads((R/'BUILD_MANIFEST_REV02.json').read_text())
for group in [m['files'],m['binaries']]:
 for p,h in group.items():
  if sha(p)!=h:raise RuntimeError('identity drift: '+p)
spec=json.loads((W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/configs/candidate_spec.json').read_text());env={**os.environ,**spec['environment'],'ASAN_OPTIONS':'detect_leaks=0','UBSAN_OPTIONS':'halt_on_error=1','OMP_NUM_THREADS':'1'}
root=R/'focus';root.mkdir();results={}
for v in ['baseline','isolation','candidate']:
 out=root/v;out.mkdir()
 with(out/'stderr.jsonl').open('x')as se,(out/'stdout.json').open('x')as so:p=subprocess.run(['nice','-n','10',str(R/'bin'/('focus_'+v))],stdout=so,stderr=se,cwd=out,env=env,timeout=30)
 if p.returncode:raise RuntimeError('Focus failed '+v+': '+str(p.returncode))
 results[v]=json.loads((out/'stdout.json').read_text())
checks={'baseline_isolation_exact':results['baseline']==results['isolation'],'all_actual_PnP_match_recorded':all(v['actual_pnp_position_difference']<=1e-12 and v['actual_pnp_quaternion_difference']<=1e-12 for v in results.values()),'candidate_four_set_contains_PnP_center':results['candidate']['min_four_board_center_gap_m']<1e-12,'baseline_z_matches_recorded_reset':results['baseline']['model_center'][2]==json.loads((R/'FOCUS_INPUT.json').read_text())['actual_reset']['trials'][0]['state'][2],'yaw_unchanged':results['baseline']['yaw']==results['candidate']['yaw']}
(R/'FOCUS_RESULT.json').open('x').write(json.dumps({'checks':checks,'passed':all(checks.values()),'results':results,'scope':'Actual C++ widest current Armor2d -> RobustPnpSolution -> RobotModel init; no GT, no correction or downstream performance claim'},indent=2)+'\n');print(json.dumps({'checks':checks,'results':results},indent=2))
if not all(checks.values()):raise SystemExit(2)
