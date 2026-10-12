from pathlib import Path
import argparse,copy,hashlib,json,sys,tempfile,unittest
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P))
import diagnose_environment as doctor
import run_short_qualification as entry
class PreflightTests(unittest.TestCase):
 def setUp(self):
  self.t=tempfile.TemporaryDirectory();self.addCleanup(self.t.cleanup);self.d=Path(self.t.name)
  self.pre={'nvidia_gl_reported':True,'egl_smoke':{'returncode':0},'python':sys.version,'actor':{'matches_frozen':True},'model':{'matches_frozen':True}}
  self.args=argparse.Namespace(preflight=self.d/'pre.json',runtime_root=self.d/'runtime',spec=self.d/'spec.json',output=self.d/'output')
  self.args.spec.write_text(json.dumps({'id':'dynamic_t2_trusted_prior'}))
 def run_with(self):
  self.args.preflight.write_text(json.dumps(self.pre));entry.run(self.args)
 def test_digest(self):
  p=self.d/'abc';p.write_bytes(b'abc');self.assertEqual(doctor.digest(p),hashlib.sha256(b'abc').hexdigest())
 def test_missing_command_recorded(self):self.assertIn('error',doctor.command([str(self.d/'not-an-executable')]))
 def test_missing_asset_recorded(self):
  args=argparse.Namespace(actor_binary=self.d/'missing',model=None,egl_smoke=False)
  from unittest.mock import patch
  with patch.object(doctor,'command',return_value={'skipped_for_test':True}),patch.object(doctor,'probe_modules',return_value={}):result=doctor.run_probe(args)
  self.assertFalse(result['actor']['matches_frozen']);self.assertIn('error',result['actor'])
 def test_software_gl_rejected(self):
  self.pre['nvidia_gl_reported']=False
  with self.assertRaisesRegex(ValueError,'Actual NVIDIA EGL'):self.run_with()
 def test_failed_egl_rejected(self):
  self.pre['egl_smoke']['returncode']=1
  with self.assertRaisesRegex(ValueError,'Actual NVIDIA EGL'):self.run_with()
 def test_wrong_python_rejected(self):
  self.pre['python']='different'
  with self.assertRaisesRegex(ValueError,'different Python'):self.run_with()
 def test_wrong_actor_rejected(self):
  self.pre['actor']['matches_frozen']=False
  with self.assertRaisesRegex(ValueError,'exact actor and model'):self.run_with()
 def test_wrong_model_rejected(self):
  self.pre['model']['matches_frozen']=False
  with self.assertRaisesRegex(ValueError,'exact actor and model'):self.run_with()
 def test_existing_episode_rejected(self):
  self.args.output.mkdir()
  with self.assertRaisesRegex(ValueError,'Never overwrite'):self.run_with()
 def test_formal_case_rejected(self):
  original=entry.P;entry.P=self.d;self.addCleanup(setattr,entry,'P',original)
  m=json.loads((P/'REQUIRED_INPUTS.json').read_text());c=json.loads((P/'SHORT_CASE.json').read_text());c['qualification_only']=False;c['settlement_end_s']=25.01
  (self.d/'REQUIRED_INPUTS.json').write_text(json.dumps(m));(self.d/'SHORT_CASE.json').write_text(json.dumps(c))
  with self.assertRaisesRegex(ValueError,'Short case altered'):self.run_with()
if __name__=='__main__':unittest.main(verbosity=2)
