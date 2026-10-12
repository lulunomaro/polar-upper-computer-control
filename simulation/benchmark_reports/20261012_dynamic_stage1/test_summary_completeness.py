"""Read-only original reference; mutations happen only in temporary copies."""
from pathlib import Path
import json,shutil,tempfile,unittest,os
from summarize_dynamic_stage1 import summarize
HERE=Path(__file__).resolve().parent;STAGE=Path(os.environ.get('DYNAMIC_STAGE',str(HERE.parent/'autoaim-dynamic-benchmark-stage1')));CASE='dynamic_stage1_01_constant_3.5m_s131071';ROLES=('baseline_40f7','combined_079a')
class SummaryCompleteness(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory(dir=HERE);self.addCleanup(self.tmp.cleanup);self.r=Path(self.tmp.name)
  for role in ROLES:
   src=STAGE/'formal_results/runs'/CASE/('dynamic_'+role);dst=self.r/'runs'/CASE/src.name;dst.mkdir(parents=True)
   for f in src.iterdir():
    if f.is_file():shutil.copy2(f,dst/f.name)
   name=CASE+'_'+role+'_audit.json';shutil.copy2(STAGE/'formal_results'/name,self.r/name)
  progress=json.loads((STAGE/'formal_results/PROGRESS.json').read_text());progress['records']=[r for r in progress['records'] if r['case']==CASE];progress['completed_runs']=len(progress['records']);(self.r/'PROGRESS.json').write_text(json.dumps(progress))
 def get(self):return summarize(STAGE,self.r)
 def mutate_summary(self,key,value):
  p=self.r/'runs'/CASE/'dynamic_baseline_40f7/summary.json';j=json.loads(p.read_text());j[key]=value;p.write_text(json.dumps(j))
 def test_all_six_registered_rows_are_preserved(self):
  j=self.get();self.assertEqual(len(j['rows']),6);self.assertEqual(j['completed_audited_pairs'],1);self.assertTrue(all(v['status']=='not_run' for row in j['rows'][1:] for v in row['variants'].values()))
 def test_missing_audit_is_not_completed(self):
  (self.r/(CASE+'_baseline_40f7_audit.json')).unlink()
  with self.assertRaises(ValueError):self.get()
 def test_failure_takes_priority_over_summary(self):
  (self.r/'runs'/CASE/'dynamic_baseline_40f7/failure.json').write_text('{"reason":"synthetic corruption test"}');p=self.r/'PROGRESS.json';v=json.loads(p.read_text());v['records']=[r for r in v['records'] if r['role']!='baseline_40f7'];v['completed_runs']=len(v['records']);p.write_text(json.dumps(v));j=self.get();self.assertEqual(j['completed_audited_pairs'],0);self.assertEqual(j['rows'][0]['variants']['baseline_40f7']['status'],'failed')
 def test_audit_without_terminal_progress_stays_pending(self):
  (self.r/'PROGRESS.json').unlink();j=self.get();self.assertEqual(j['completed_audited_pairs'],0);self.assertEqual(j['rows'][0]['variants']['baseline_40f7']['status'],'summary_present_audit_pending')
 def test_duplicate_terminal_progress_rejected(self):
  p=self.r/'PROGRESS.json';j=json.loads(p.read_text());j['records'].append(j['records'][0]);j['completed_runs']+=1;p.write_text(json.dumps(j))
  with self.assertRaises(ValueError):self.get()
 def test_wrong_role_rejected(self):
  self.mutate_summary('variant','dynamic_combined_079a')
  with self.assertRaises(ValueError):self.get()
 def test_wrong_lock_rejected(self):
  self.mutate_summary('execution_lock_sha256','0'*64)
  with self.assertRaises(ValueError):self.get()
 def test_raw_bytes_after_audit_changed_rejected(self):
  p=self.r/'runs'/CASE/'dynamic_baseline_40f7/actor.jsonl.gz';p.write_bytes(p.read_bytes()+b'extra')
  with self.assertRaises(ValueError):self.get()
 def test_censoring_mismatch_rejected(self):
  self.mutate_summary('first_kill',{'event':False,'time_s':4.5})
  with self.assertRaises(ValueError):self.get()
 def test_absolute_elapsed_confusion_rejected(self):
  self.mutate_summary('first_kill',{'event':True,'time_s':6.5,'absolute_first_death_s':6.5})
  with self.assertRaises(ValueError):self.get()
if __name__=='__main__':unittest.main()
