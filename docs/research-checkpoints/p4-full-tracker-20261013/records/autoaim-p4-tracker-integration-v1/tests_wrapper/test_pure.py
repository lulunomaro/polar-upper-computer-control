import copy,importlib.util,json,struct,sys,unittest
from pathlib import Path
R=Path(__file__).resolve().parents[1];W=R.parent;sys.path.insert(0,str(R/'scripts'))
from prepare_inputs import validate
from compare import equal
class Pure(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.rows=[json.loads(l)for l in (W/'autoaim-angular-continuous-q-candidate-v1/inputs/development03.jsonl').read_text().splitlines()]
 def test_original_schedule(self):self.assertEqual(len(validate(self.rows)),901)
 def bad(self,fn):
  x=copy.deepcopy(self.rows);fn(x)
  with self.assertRaises(ValueError):validate(x)
 def test_clock_regression(self):self.bad(lambda x:x[1].__setitem__('control_time_ns',0))
 def test_bad_human_clock(self):self.bad(lambda x:x[1].__setitem__('time_s',2))
 def test_episode(self):self.bad(lambda x:x[0]['frame'].__setitem__('episode',1))
 def test_exposure(self):self.bad(lambda x:x[0]['observation_replay'].__setitem__('exposure_ns',3))
 def test_no_untyped_bars(self):self.bad(lambda x:x[0]['observation_replay'].__setitem__('lightbars',[[1,2,3,4]]))
 def test_explicit_t0_required(self):self.bad(lambda x:x[0]['observation_replay'].__setitem__('armors2d',[{}]))
 def test_ieee_signed_zero(self):self.assertFalse(equal(0.,-0.))
 def test_type_bool_int(self):self.assertFalse(equal(True,1))
 def test_nested_ieee(self):self.assertTrue(equal({'a':[1,.5,None]},{'a':[1,.5,None]}))
if __name__=='__main__':unittest.main()
