"""No inference/rendering: isolated interpreter and dependency identity checks."""
from pathlib import Path
import json,subprocess,sys,tempfile,unittest,os,py_compile
HERE=Path(__file__).resolve().parents[1];sys.path.insert(0,str(HERE))
import python_runtime_identity as identity
class RuntimeIdentityTests(unittest.TestCase):
 def test_command_disables_external_python_paths_and_caches(self):
  env=dict(os.environ,PYTHONPATH='/tmp/not-the-frozen-runtime',PYTHONOPTIMIZE='2')
  c=subprocess.run(identity.command()+['-c','import sys,json;print(json.dumps([sys.flags.isolated,sys.flags.dont_write_bytecode,sys.flags.optimize,sys.pycache_prefix,sys.path]))'],env=env,capture_output=True,text=True,check=True)
  isolated,no_cache,opt,prefix,path=json.loads(c.stdout)
  self.assertEqual((isolated,no_cache,opt),(1,1,0));self.assertEqual(prefix,str(identity.CACHE_PREFIX));self.assertNotIn('/tmp/not-the-frozen-runtime',path)
 def test_unisolated_current_process_is_rejected(self):
  if sys.flags.isolated:self.skipTest('Test runner is already isolated')
  with self.assertRaises(ValueError):identity.require_current()
 def test_existing_cache_prefix_is_rejected(self):
  with tempfile.TemporaryDirectory() as d:
   old=identity.CACHE_PREFIX;identity.CACHE_PREFIX=Path(d)
   try:
    with self.assertRaises(ValueError):identity.command()
   finally:identity.CACHE_PREFIX=old
 def test_import_file_add_delete_change_visible(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/'x.py';p.write_text('x=1\n');a=identity.tree_files(d);p.write_text('x=2\n');self.assertNotEqual(a,identity.tree_files(d));p.unlink();self.assertNotEqual(a,identity.tree_files(d));p.write_text('x=1\n');(Path(d)/'extra.py').write_text('x=1\n');self.assertNotEqual(a,identity.tree_files(d))
 def test_bytecode_caches_excluded_because_entry_bypasses_them(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/'x.py';p.write_text('x=1\n');a=identity.tree_files(d);c=Path(d)/'__pycache__';c.mkdir();(c/'x.pyc').write_bytes(b'not trusted');self.assertEqual(a,identity.tree_files(d))
 def test_sourceless_legacy_bytecode_is_bound(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/'legacy.py';p.write_text('VALUE=1701\n');cache=Path(d)/'legacy.pyc';py_compile.compile(str(p),cfile=str(cache),doraise=True);p.unlink()
   files=identity.tree_files(d);self.assertIn(str(cache),files)
   c=subprocess.run(identity.command()+['-c',"import sys;sys.path.insert(0,sys.argv[1]);import legacy;print(legacy.VALUE)",d],capture_output=True,text=True,check=True);self.assertEqual(c.stdout.strip(),'1701')
   before=files[str(cache)]['sha256'];cache.write_bytes(cache.read_bytes()+b'extra');self.assertNotEqual(before,identity.tree_files(d)[str(cache)]['sha256'])
 def test_actual_dependency_probe(self):
  j=identity.capture();self.assertEqual(j['schema'],'dynamic-python-runtime-identity-v1');self.assertGreater(len(j['files']),1000)
  packages={x['name'].lower():x['version'] for x in j['packages']};self.assertEqual(packages['mujoco'],'3.15.0');self.assertEqual(packages['numpy'],'2.2.6');self.assertEqual(packages['pillow'],'12.3.0')
  self.assertEqual(j['venv_path'],str((HERE/'runtime/.venv').resolve()));self.assertIn(j['executable_path'],j['files']);self.assertFalse(identity.CACHE_PREFIX.exists())
if __name__=='__main__':unittest.main()
