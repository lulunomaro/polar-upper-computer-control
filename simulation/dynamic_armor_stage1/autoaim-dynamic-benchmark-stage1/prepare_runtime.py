"""Prepare an isolated dynamic runner; no actor, model, simulation or network calls."""
from pathlib import Path
import argparse,hashlib,json,shutil,sys,os
if sys.flags.optimize:raise RuntimeError('Run without -O; source identity assertions are required')
P=Path(__file__).resolve().parent;sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def write(p,j):p.write_text(json.dumps(j,indent=2,ensure_ascii=False)+'\n')
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--baseline',type=Path,required=True);ap.add_argument('--combined',type=Path,required=True);args=ap.parse_args();b=args.baseline.resolve();n=args.combined.resolve();out=P/'runtime'
 if out.exists():raise RuntimeError('Refuse to overwrite dynamic runtime')
 sys.path.insert(0,str(P/'dependency_verifiers'))
 from source_identity_preflight import check_distinct_source_pair
 from run_registered_source_regression import check_root
 check_distinct_source_pair(b,n);check_root(b);check_root(n)
 plan_path=P/'registration/DYNAMIC_STAGE1_PLAN.json';assert sha(plan_path)=='5c7922c402bfe0970f64a374bff399768abe237b2f3087eb3133e69a11dfc674';plan=json.loads(plan_path.read_text());out.mkdir()
 for folder in ['benchmark','vendor','geometry_revision','timing_revision']:
  shutil.copytree(b/folder,out/folder,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
 shutil.copytree(P/'qualification_source/dynamic_revision',out/'dynamic_revision',ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
 (out/'.venv').symlink_to(b/'.venv',target_is_directory=True)
 (out/'configs').mkdir();(out/'registration').mkdir();origins={}
 for role,root,vid in [('baseline_40f7',b,'dynamic_baseline_40f7'),('combined_079a',n,'dynamic_combined_079a')]:
  p=root/'headless_rebuild/configs/candidate_spec.json';s=json.loads(p.read_text());origin_sha=sha(p)
  for k in ('binary','executor_yaml','autoaim_config','model_share'):
   original=Path(s[k]);original=original if original.is_absolute() else (p.parent/original).resolve();s[k]=os.path.relpath(original,out/'configs')
  s.update(protocol_id=plan['protocol_id'],id=vid,original_spec_sha256=origin_sha)
  s['source_identity']={'commit':plan['source_commits'][role],'scope':'fixed source in independently versioned dynamic kinematic fixture'}
  s['known_asymmetry']={'both_variants_support_muzzle_offset':True,'configured_muzzle_offset_pitchlink_m':[.38,0.,0.],'note':'The old source applies this origin only on its fallback path; the combined source contains the accepted full origin/convergence repair. Source behavior is not rewritten by this fixture.'}
  write(out/'configs'/(role+'_spec.json'),s);origins[role]={'source_commit':plan['source_commits'][role],'original_spec_sha256':origin_sha,'original_execution_lock_sha256':sha(root/'registration/EXECUTION_LOCK.json'),'new_spec_sha256':sha(out/'configs'/(role+'_spec.json'))}
 registry=out/'benchmark/registry.py';original=registry.read_text();import ast
 s='"""Dynamic-stage identity and unchanged stable random/hash utilities."""\nimport hashlib,json\nVARIANTS = ("dynamic_baseline_40f7", "dynamic_combined_079a")\n\n'+'\n\n'.join(ast.get_source_segment(original,node) for node in ast.parse(original).body if isinstance(node,ast.FunctionDef) and node.name in ('digest','uniform'))+'\n';registry.write_text(s)
 runner=out/'benchmark/runner.py';s=runner.read_text();s=s.replace('portable-rmcs-distance-dr-timing-v4',plan['protocol_id']);s=s.replace('if spec["id"]=="user_07pitch_rebuilt":','if spec["id"] in VARIANTS:');s=s.replace('from benchmark.scene import create_scene,target_command,desired_rate,corrupt_image,ROSTER','from benchmark.scene import corrupt_image,ROSTER\n    from dynamic_revision.scene import create_scene,target_command,desired_rate');s=s.replace('from benchmark.plant import BenchSimulation','from dynamic_revision.plant import DynamicBenchSimulation');s=s.replace('sim=BenchSimulation(render=False,model_xml=xml,roster=ROSTER,spawns=spawns,','sim=DynamicBenchSimulation(case=case,render=False,model_xml=xml,roster=ROSTER,spawns=spawns,');s=s.replace('ROOT/"timing_revision")','ROOT/"timing_revision",ROOT/"dynamic_revision")');s=s.replace('timing_isolation_qualified','dynamic_kinematics_qualified');s=s.replace('controlled_timing_isolation_only','controlled_dynamic_kinematic_diagnostic');s=s.replace('qualification_scope="timing_isolation_only"','qualification_scope="dynamic_kinematic_diagnostic"');s=s.replace('Only the fixed timing diagnostic pair is qualified','Only pre-registered dynamic pairs are qualified');s=s.replace('target_qpos=sim.data.qpos[sim.qindices["blue_infantry"]].tolist()))','target_qpos=sim.data.qpos[sim.qindices["blue_infantry"]].tolist(),\n                        dynamic_state=sim.dynamic_snapshot(step*500000)))');runner.write_text(s)
 for registered in sorted((P/'registration').glob('*.json')):shutil.copy2(registered,out/'registration'/registered.name)
 write(out/'registration/matrix.json',plan['cases'])
 protocol={'protocol_id':plan['protocol_id'],'status':'registered_not_qualified_or_executed','source_roles':origins,'base_protocol_sha256':plan['base_protocol_sha256'],'dynamic_plan_sha256':sha(plan_path),'sampling':{'physics_hz':2000,'capture_hz':80,'detector_opportunities_hz':36,'control_hz':100,'fire_level_delay_ns':40000000},'definition':'All six mechanisms use exogenous analytic target pose/velocity; target truth is only validation/logging, not source input. Reference K/D, visual fixture, detector, source configs, UID and fire transport retained.','qualification':'Synthetic imaging domain remains unqualified; kinematic/mathematical and source-safety gates required before controlled diagnostics.'};write(out/'registration/protocol.json',protocol);write(out/'registration/REGISTRATION_SHA256.json',{p.name:sha(p) for p in sorted((out/'registration').glob('*.json'))})
 write(P/'PREPARED_RUNTIME.json',{'status':'prepared_not_qualified','plan_sha256':sha(plan_path),'original_source_roles':origins,'base_runner_sha256':sha(b/'benchmark/runner.py'),'new_runner_sha256':sha(runner),'dynamic_module':'copied from preserved qualified source; pre-native snapshot and native qualification still required','rendering_or_actor_execution_performed':False})
 print(json.dumps({'status':'prepared_not_qualified','root':str(out),'runner_sha256':sha(runner)}))
if __name__=='__main__':main()
