import io,json,subprocess,sys,tempfile,unittest
from pathlib import Path
from unittest import mock
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'scripts'))
import run_isolation as run
class Child:
 def __init__(self,behavior='ok'):self.pid=999999;self.stderr=io.BytesIO(b'{"event":"test"}\npartial');self.n=0;self.behavior=behavior
 def wait(self,timeout):
  self.n+=1
  if self.behavior=='timeout'and self.n==1:raise subprocess.TimeoutExpired('fake',timeout)
  return 0
class Runner(unittest.TestCase):
 def test_pump_preserves_nonnewline(self):
  import gzip,hashlib
  with tempfile.TemporaryDirectory()as d:
   out=Path(d)/'events.gz'
   with mock.patch.object(run.subprocess,'Popen',return_value=Child()),mock.patch.object(run.os,'killpg'):
    r=run.invoke(['fake'],io.BytesIO(),io.BytesIO(),out,{})
   expected=b'{"event":"test"}\npartial'
   self.assertEqual(gzip.decompress(out.read_bytes()),expected);self.assertEqual(r['raw_stderr_sha256'],hashlib.sha256(expected).hexdigest());self.assertTrue(r['pump_joined'])
 def test_timeout_owned_group(self):
  with tempfile.TemporaryDirectory()as d:
   with mock.patch.object(run.subprocess,'Popen',return_value=Child('timeout')),mock.patch.object(run.os,'killpg')as kill:
    r=run.invoke(['fake'],io.BytesIO(),io.BytesIO(),Path(d)/'events.gz',{})
   self.assertTrue(r['timeout']);self.assertEqual([x.args[1]for x in kill.call_args_list],[run.signal.SIGTERM,run.signal.SIGKILL])
 def test_archive_error_not_success(self):
  with tempfile.TemporaryDirectory()as d:
   out=Path(d)/'events.gz';out.write_bytes(b'prior')
   with mock.patch.object(run.subprocess,'Popen',return_value=Child()),mock.patch.object(run.os,'killpg'):
    r=run.invoke(['fake'],io.BytesIO(),io.BytesIO(),out,{})
   self.assertTrue(r['pump_errors']);self.assertEqual(out.read_bytes(),b'prior')
 def test_optimized_entries_refuse(self):
  for script in ['prepare_inputs.py','build.py','run_isolation.py']:
   for flag in ['-O','-OO']:
    p=subprocess.run([sys.executable,flag,str(R/'scripts'/script)],capture_output=True,text=True)
    self.assertNotEqual(p.returncode,0);self.assertIn('Refuses',p.stderr)
 def test_no_candidate_cli(self):
  p=subprocess.run([sys.executable,str(R/'scripts/run_isolation.py'),'--source-seal','no','--mode','RC','--stream','none'],capture_output=True,text=True)
  self.assertNotEqual(p.returncode,0);self.assertIn('invalid choice',p.stderr)
if __name__=='__main__':unittest.main()
