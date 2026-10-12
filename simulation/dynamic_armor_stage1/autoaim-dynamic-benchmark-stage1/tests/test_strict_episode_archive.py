"""Small synthetic records for the archive validator; never simulator scores."""
import copy,gzip,hashlib,json,pathlib,shutil,sys,tempfile,unittest
P=pathlib.Path(__file__).resolve().parents[1];R=P/'runtime';sys.path[:0]=[str(P),str(R),str(R/'vendor')]
from validate_saved_dynamic_episode import validate
from dynamic_revision.scene import create_scene
from benchmark.runner import resolve_spec
H=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
class StrictSavedEpisode(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  cls.original=P/'test_fixtures'
  cls.actor=json.loads((cls.original/'candidate_02_first_actor.json').read_text())
  with gzip.open(P/'cpu_qualification_evidence/full-duration-attempt02/dynamic_stage1_06_combined_3.5m_s131071/actual_motion_snapshots.jsonl.gz','rt') as f:cls.dynamic=json.loads(next(f))
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory(dir=P);self.addCleanup(self.tmp.cleanup);self.d=pathlib.Path(self.tmp.name);d=self.d
  c=json.loads((P/'registration/DYNAMIC_STAGE1_PLAN.json').read_text())['cases'][-1];c=copy.deepcopy(c);c.pop('case_sha256');c.update(pair_id='synthetic_archive_unit_fixture',warmup_s=0.,scoring_end_s=.01,settlement_end_s=.01);c['case_sha256']=hashlib.sha256(json.dumps(c,sort_keys=True,separators=(',',':')).encode()).hexdigest();self.case=c;self.write('case.json',c)
  xml,_,actual,nominal,visual=create_scene(c);(d/'scene.xml').write_text(xml);assets=resolve_spec(R/'configs/baseline_40f7_spec.json')[1]
  impl={str(p.relative_to(R)):H(p) for folder in ('benchmark','vendor/rm_match','geometry_revision','timing_revision','dynamic_revision') for p in sorted((R/folder).rglob('*')) if p.is_file() and p.suffix in ('.py','.xml')}
  self.prov={'case':c,'asset_hashes':assets,'variant':'dynamic_baseline_40f7','protocol_id':'portable-rmcs-dynamic-kinematic-stage1-v1','adapter_identity':'rmcs-sync-rebuild-v2','all_delivered_pixels_archived':True,'scene_sha256':H(d/'scene.xml'),'implementation_sha256':impl,'actual_camera':actual.manifest(),'declared_actor_camera':nominal.manifest(),'visual':visual};self.write('provenance.json',self.prov)
  self.a=copy.deepcopy(self.actor);self.e={'step':0,'time_s':0.,'dynamic_state':copy.deepcopy(self.dynamic)};self.rows()
  (d/'source').mkdir();(d/'source/tracking_mode').write_text('multi_ekf\n');(d/'source/rmcs_stderr.log').write_text('');(d/'input_frames').mkdir();shutil.copy2(self.original/'candidate_02_initial_input.png',d/'input_frames/000000.png')
  self.s={'case_sha256':c['case_sha256'],'pair_id':c['pair_id'],'protocol_id':self.prov['protocol_id'],'variant':self.prov['variant'],'asset_hashes':assets,'source_calls':1,'tracking_fraction':0.,'counts':{'delivered_frames':1,'scoring_delivered_frames':1,'detector_calls':0,'scoring_detector_calls':0,'scoring_ticks':1,'tracking_ticks':0,'source_fire_ticks':0,'applied_fire_ticks':0,'fire_without_tracking':0,'fire_with_stale_target':0}}
 def write(self,name,obj):(self.d/name).write_text(json.dumps(obj))
 def rows(self):
  for name,row in [('actor',self.a),('environment',self.e)]:
   with gzip.open(self.d/(name+'.jsonl.gz'),'wt') as f:f.write(json.dumps(row)+'\n')
 def check(self):return validate(self.d,self.s,expected_source_calls=1,expected_inputs=1,root=R)
 def reject(self):
  with self.assertRaises((ValueError,KeyError,FileNotFoundError,OSError,TypeError)):self.check()
 def test_complete_synthetic_record_positive(self):self.assertEqual(self.check()['decoded_and_hashed_input_frames'],1)
 def test_fake_png(self):(self.d/'input_frames/000000.png').write_text('not a PNG');self.reject()
 def test_renamed_png(self):(self.d/'input_frames/000000.png').rename(self.d/'input_frames/garbage.png');self.reject()
 def test_wrong_bgr_hash(self):self.a['request']['frame']['image']['sha256']='0'*64;self.rows();self.reject()
 def test_wrong_frame_id(self):self.a['request']['frame']['frame_id']=1;self.rows();self.reject()
 def test_wrong_control_tick(self):self.a['step']=20;self.rows();self.reject()
 def test_wrong_native_clock(self):self.a['response']['clock_time_ns']=1;self.rows();self.reject()
 def test_missing_request(self):self.a.pop('request');self.rows();self.reject()
 def test_native_status_failure(self):self.a['response']['status']='failure';self.rows();self.reject()
 def test_missing_provenance(self):(self.d/'provenance.json').rename(self.d/'removed_provenance.json');self.reject()
 def test_incomplete_implementation_coverage(self):self.prov['implementation_sha256']={};self.write('provenance.json',self.prov);self.reject()
 def test_false_scene_even_with_updated_provenance(self):(self.d/'scene.xml').write_text('<mujoco><worldbody/></mujoco>');self.prov['scene_sha256']=H(self.d/'scene.xml');self.write('provenance.json',self.prov);self.reject()
 def test_empty_residual(self):self.e['dynamic_state']['plates'][0]['max_abs_residual']={};self.rows();self.reject()
 def test_empty_actual(self):self.e['dynamic_state']['plates'][0]['actual']={};self.rows();self.reject()
 def test_forged_actual_and_reported_zero_error(self):self.e['dynamic_state']['plates'][0]['actual']['center_world_m'][0]+=.001;self.rows();self.reject()
 def test_forged_expected(self):self.e['dynamic_state']['plates'][0]['expected']['center_world_m'][0]+=.001;self.rows();self.reject()
 def test_wrong_source_asset(self):self.s['asset_hashes']=dict(self.s['asset_hashes'],binary='0'*64);self.reject()
 def test_source_packet_target_truth(self):self.a['request']['frame']['target_position']=[1,2,3];self.rows();self.reject()
 def test_wrong_summary_counter(self):self.s['counts']['tracking_ticks']=1;self.reject()
 def test_missing_source_mode(self):(self.d/'source/tracking_mode').rename(self.d/'removed_mode');self.reject()
if __name__=='__main__':unittest.main()
