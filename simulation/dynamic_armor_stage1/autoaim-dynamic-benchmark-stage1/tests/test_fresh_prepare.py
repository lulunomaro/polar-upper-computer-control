"""Regenerate the dynamic runtime in a fresh directory without actor/rendering."""
from pathlib import Path
import hashlib,json,shutil,subprocess,sys,tempfile,unittest
HERE=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
class FreshPrepare(unittest.TestCase):
 def test_fresh_runtime_contains_all_qualified_code(self):
  with tempfile.TemporaryDirectory(dir=HERE) as d:
   p=Path(d);shutil.copy2(HERE/'prepare_runtime.py',p/'prepare_runtime.py')
   for name in ('registration','dependency_verifiers'):shutil.copytree(HERE/name,p/name,ignore=shutil.ignore_patterns('__pycache__'))
   shutil.copytree(HERE/'qualification_source/dynamic_revision',p/'qualification_source/dynamic_revision',ignore=shutil.ignore_patterns('__pycache__'))
   args=[sys.executable,str(p/'prepare_runtime.py'),'--baseline',str(HERE.parent/'autoaim-benchmark-repro-timing-v4'),'--combined',str(HERE.parent/'autoaim-benchmark-repro-timing-v4-latest')]
   r=subprocess.run(args,capture_output=True,text=True);self.assertEqual(r.returncode,0,r.stderr)
   for folder in ('benchmark','vendor','geometry_revision','timing_revision','dynamic_revision'):
    expected={str(x.relative_to(HERE/'runtime'/folder)):sha(x) for x in (HERE/'runtime'/folder).rglob('*') if x.is_file() and '__pycache__' not in x.parts}
    actual={str(x.relative_to(p/'runtime'/folder)):sha(x) for x in (p/'runtime'/folder).rglob('*') if x.is_file() and '__pycache__' not in x.parts}
    self.assertEqual(expected,actual,folder)
   self.assertEqual(json.loads((p/'runtime/registration/matrix.json').read_text()),json.loads((HERE/'registration/DYNAMIC_STAGE1_PLAN.json').read_text())['cases'])
   r=subprocess.run(args,capture_output=True,text=True);self.assertNotEqual(r.returncode,0);self.assertIn('Refuse to overwrite',r.stderr)
if __name__=='__main__':unittest.main()
