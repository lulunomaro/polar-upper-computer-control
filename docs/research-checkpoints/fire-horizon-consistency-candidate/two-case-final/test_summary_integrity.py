"""Negative tests mutate only private temporary copies; no scored reruns."""
from pathlib import Path
import copy,json,shutil,tempfile,unittest
from summarize_t3b import validate_terminal,read,S,build
CASE='dynamic_stage1_03_sine_reversing_3.5m_s131071'
class Integrity(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.d=Path(self.tmp.name)/'case';self.d.mkdir();src=S/'formal_results'/CASE
  for f in src.iterdir():
   if f.is_file():shutil.copy2(f,self.d/f.name)
  self.s=read(self.d/'summary.json');self.a=read(src.parent/(CASE+'_audit.json'));self.case=read(self.d/'case.json');self.progress=read(src.parent/'PROGRESS.json');self.lock=S/'runtime/registration/EXECUTION_LOCK.json'
 def valid(self):return validate_terminal(self.d,self.s,self.a,self.case,self.progress,self.lock)
 def test_saved_case_passes(self):self.valid()
 def test_declared_zero_shot_rate_is_null(self):
  import importlib.util
  spec=importlib.util.spec_from_file_location('frozen_scoring',S/'runtime/benchmark/scoring.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);c=m.cohort([],[],2.,22.)
  self.assertEqual(c['launched'],0);self.assertEqual(c['resolved'],0);self.assertIsNone(c['valid_hits_per_launched'])
 def test_declared_absent_and_late_death_are_censored(self):
  import importlib.util
  spec=importlib.util.spec_from_file_location('frozen_scoring',S/'runtime/benchmark/scoring.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
  for events in ([],[{'type':'death','robot_id':'blue_infantry','sim_time':22.1}]):
   k=m.first_kill(events,2.,22.);self.assertFalse(k['event']);self.assertIsNone(k['time_s']);self.assertEqual(k['restricted_time_s'],20.)

 def test_missing_terminal_rejected(self):
  self.progress={}
  with self.assertRaises(ValueError):self.valid()
 def test_duplicate_terminal_rejected(self):
  self.progress['records'].append(copy.deepcopy(self.progress['records'][0]))
  with self.assertRaises(ValueError):self.valid()
 def test_failure_file_takes_priority(self):
  (self.d/'failure.json').write_text('{}')
  with self.assertRaises(ValueError):self.valid()
 def test_wrong_role(self):
  self.s['variant']='dynamic_combined_079a'
  with self.assertRaises(ValueError):self.valid()
 def test_wrong_lock(self):
  self.s['execution_lock_sha256']='0'*64
  with self.assertRaises(ValueError):self.valid()
 def test_wrong_assets(self):
  self.s['asset_hashes']['binary']='0'*64
  with self.assertRaises(ValueError):self.valid()
 def test_raw_actor_mutation(self):
  f=self.d/'actor.jsonl.gz';f.write_bytes(f.read_bytes()+b'bad')
  with self.assertRaises(ValueError):self.valid()
 def test_elapsed_absolute_confusion(self):
  self.s['first_kill']['time_s']=999.0
  with self.assertRaises(ValueError):self.valid()
 def test_fake_censor(self):
  self.s['first_kill']['event']=not self.s['first_kill']['event']
  with self.assertRaises(ValueError):self.valid()
 def test_changed_raw_firstdeath(self):
  self.s['first_kill']['absolute_first_death_s']=22.1
  with self.assertRaises(ValueError):self.valid()
 def test_counter_mismatch(self):
  self.s['counts']['source_fire_ticks']+=1
  with self.assertRaises(ValueError):self.valid()
 def test_tracking_fraction_mismatch(self):
  self.s['tracking_fraction']=1.0
  with self.assertRaises(ValueError):self.valid()
 def test_incomplete_frames_audit(self):
  self.a['record_integrity']['decoded_and_hashed_input_frames']=900
  with self.assertRaises(ValueError):self.valid()
 def test_zero_shot_not_one(self):
  self.s['windows']['own_first_life']['valid_hits_per_launched']=1.0
  with self.assertRaises(ValueError):self.valid()
 def test_two_original_cases_and_exact_t2_columns(self):
  old=read(S.parent/'autoaim-t2-stage1-analysis/RESULTS_FINAL.json');old={r['pair_id']:r for r in old['rows']};new=build();self.assertEqual(len(new['rows']),2)
  self.assertEqual([r['mechanism'] for r in new['rows']],['sine_reversing','whole_target_vertical_sine'])
  for row in new['rows']:self.assertEqual(row['variants']['t2_trusted_prior'],old[row['pair_id']]['variants']['t2_trusted_prior'])
if __name__=='__main__':unittest.main(verbosity=2)
