import tempfile,pathlib,json,gzip,unittest,sys,copy
P=pathlib.Path(__file__).resolve().parents[1];sys.path.insert(0,str(P));from audit_dynamic_contact_sensitivity import audit
class ContactSensitivity(unittest.TestCase):
 def fixture(self,normal=12.,initial=22.5,flight=.1):
  d=pathlib.Path(self.tmp.name);(d/'case.json').write_text(json.dumps({'pair_id':'fixture'}));self.dump(d/'launches.json.gz',[{'uid':'0:0','time_s':2.,'launch_velocity_world_mps':[initial,0.,0.]}]);self.dump(d/'contacts.json.gz',[{'projectile':'0:0','geom':'blue_infantry__armor_front','sim_time':2.+flight,'normal_speed':normal,'damage_applied':True}]);b=d/'bounds.json';b.write_text(json.dumps({'rows':[{'pair_id':'fixture','total_relative_normal_speed_bound_m_s':.01,'projectile_speed_required_upper_bound_m_s':250.}]}));return d,b
 def setUp(self):self.tmp=tempfile.TemporaryDirectory(dir=P);self.addCleanup(self.tmp.cleanup)
 def dump(self,p,j):
  with gzip.open(p,'wt') as f:json.dump(j,f)
 def test_sensitive_does_not_change_credit(self):
  d,b=self.fixture();r=audit(d,b);self.assertEqual(r['threshold_sensitive_contacts'],1);self.assertTrue(r['records'][0]['recorded_damage_applied'])
 def test_positive_and_negative_outside_bound(self):
  for v in (11.98,12.02):
   d,b=self.fixture(v);self.assertEqual(audit(d,b)['threshold_sensitive_contacts'],0)
 def test_above_velocity_assumption_rejected(self):
  d,b=self.fixture(initial=251.)
  with self.assertRaises(ValueError):audit(d,b)
 def test_lifetime_scope_rejected(self):
  d,b=self.fixture(flight=3.1)
  with self.assertRaises(ValueError):audit(d,b)
 def test_nonfinite_rejected(self):
  d,b=self.fixture(float('nan'))
  with self.assertRaises(ValueError):audit(d,b)
 def test_static_contact_not_counted_as_armor(self):
  d,b=self.fixture();self.dump(d/'contacts.json.gz',[{'projectile':'0:0','geom':'fixture_floor'}]);r=audit(d,b);self.assertEqual(r['armor_contact_count'],0)
if __name__=='__main__':unittest.main()
