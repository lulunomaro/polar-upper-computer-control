"""No rendering or native inference: fail-closed identity and registration checks."""
import copy,importlib.util,json,pathlib,sys,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1];R=ROOT/'runtime';sys.path.insert(0,str(R))
from benchmark.runner import resolve_spec
from benchmark.registry import digest,VARIANTS
class IdentityAndRegistration(unittest.TestCase):
 def spec(self):
  p=R/'configs/baseline_40f7_spec.json';s=json.loads(p.read_text())
  for k in ('binary','executor_yaml','autoaim_config','model_share'):
   v=pathlib.Path(s[k]);s[k]=str((p.parent/v).resolve()) if not v.is_absolute() else str(v)
  return s
 def rejected(self,mutate):
  s=self.spec();mutate(s)
  with tempfile.TemporaryDirectory(dir=ROOT) as d:
   p=pathlib.Path(d)/'spec.json';p.write_text(json.dumps(s))
   with self.assertRaises(ValueError):resolve_spec(p)
 def test_both_actual_specs_and_source_roles(self):
  found=[]
  for p in (R/'configs').glob('*_spec.json'):
   s,h=resolve_spec(p);found.append(s['id']);self.assertEqual(s['sha256']['binary'],h['binary']);self.assertEqual(s['runtime_mode_contents'],'multi_ekf\n')
  self.assertEqual(set(found),set(VARIANTS))
 def test_wrong_protocol(self):self.rejected(lambda s:s.update(protocol_id='portable-rmcs-distance-dr-timing-v4'))
 def test_wrong_variant(self):self.rejected(lambda s:s.update(id='upstream_4f434095_rebuilt'))
 def test_wrong_binary_hash(self):self.rejected(lambda s:s['sha256'].update(binary='0'*64))
 def test_wrong_executor_hash(self):self.rejected(lambda s:s['sha256'].update(executor_yaml='0'*64))
 def test_wrong_mode(self):self.rejected(lambda s:s.update(runtime_mode_contents='simple\n'))
 def test_wrong_mode_hash(self):self.rejected(lambda s:s['sha256'].update(runtime_mode='0'*64))
 def test_unexpected_environment(self):self.rejected(lambda s:s['environment'].update(AUTOAIM_CONFIG='other.yaml'))
 def test_registry_locked(self):
  plan=json.loads((ROOT/'registration/DYNAMIC_STAGE1_PLAN.json').read_text());m=json.loads((R/'registration/matrix.json').read_text());self.assertEqual(m,plan['cases']);self.assertEqual(len(m),6)
  for c in m:
   x=dict(c);h=x.pop('case_sha256');self.assertEqual(digest(x),h)
   x['distance_m']+=.1;self.assertNotEqual(digest(x),h)
 def test_no_target_fields_added_to_actor_construction(self):
  # The image/own-state packet construction remains byte-for-byte the v4 block.
  base=(ROOT.parent/'autoaim-benchmark-repro-timing-v4/benchmark/runner.py').read_text();new=(R/'benchmark/runner.py').read_text()
  for start,end in [('frame=dict(schema=','frame_id+=1'),('packet=dict(', 'response=client.control(packet)')]:
   self.assertEqual(base[base.index(start):base.index(end)],new[new.index(start):new.index(end)])
if __name__=='__main__':unittest.main()
