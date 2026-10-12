import copy,sys,unittest,math
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));from geometry import *
class Tests(unittest.TestCase):
 def setUp(self):self.s=np.array([3.5,0.,-.3,.1,.2,.3,.37,2.,.31,.26,.12]);self.g=source_geometry(self.s)
 def test_identity(self):self.assertEqual(geometry_error(self.g,self.g)['four_center_rms_m'],0.)
 def test_all_permutations(self):
  for ids in PERMUTATIONS:
   other={k:v[ids] for k,v in self.g.items() if k!='source_center'};self.assertLess(geometry_error(other,self.g)['four_center_rms_m'],1e-14)
 def test_translation(self):
  other={k:v.copy() for k,v in self.g.items()};delta=np.array([.1,-.2,.3]);other['centers']+=delta;other['corners']+=delta
  self.assertAlmostEqual(geometry_error(other,self.g)['four_center_rms_m'],np.linalg.norm(delta))
 def test_symmetric_quarter_turn(self):
  s=self.s.copy();s[9]=s[8];s[10]=0;g=source_geometry(s);s[6]+=math.pi/2;other=source_geometry(s);self.assertLess(geometry_error(other,g)['four_center_rms_m'],1e-14);self.assertGreater(np.linalg.norm(other['centers']-g['centers']),.1)
 def test_locked_assignment_does_not_follow_phase(self):
  s=self.s.copy();s[9]=s[8];s[10]=0;g=source_geometry(s);s[6]+=math.pi/2;other=source_geometry(s);self.assertLess(geometry_error(other,g)['four_center_rms_m'],1e-14);self.assertGreater(geometry_error(other,g,[0,1,2,3])['four_center_rms_m'],.3)
 def test_asymmetric_angle_only(self):
  s=self.s.copy();s[6]+=math.pi/2;self.assertGreater(geometry_error(source_geometry(s),self.g)['four_center_rms_m'],.05)
 def test_complete_quarter_relabel(self):
  s=self.s.copy();s[6]+=math.pi/2;s[8],s[9]=self.s[9],self.s[8];s[2]+=s[10];s[10]*=-1;self.assertLess(geometry_error(source_geometry(s),self.g)['four_center_rms_m'],1e-14)
 def test_collapse_not_four_nearest(self):
  other={k:np.repeat(v[:1],4,axis=0) for k,v in self.g.items() if k!='source_center'};e=geometry_error(other,self.g);self.assertGreater(e['four_center_rms_m'],.2);self.assertGreater(e['center_hausdorff_m'],.2);self.assertEqual(len(set(e['bijection'])),4)
 def test_normal_flip_not_hidden(self):
  other=copy.deepcopy(self.g);other['normals']*=-1;e=geometry_error(other,self.g);self.assertEqual(e['four_center_rms_m'],0);self.assertGreater(min(e['outward_normal_error_deg']),179.999)
 def test_nonfinite(self):
  s=self.s.copy();s[0]=float('nan')
  with self.assertRaises(ValueError):source_geometry(s)
 def test_missing(self):
  with self.assertRaises(ValueError):source_geometry(self.s[:10])
 def test_negative_horizon(self):
  with self.assertRaises(ValueError):source_geometry(self.s,-1)
 def test_wrap_same_geometry(self):
  s=self.s.copy();s[6]+=2*math.pi;self.assertLess(geometry_error(source_geometry(s),self.g)['four_center_rms_m'],1e-14)
 def test_lifecycle(self):
  def e(event,basis,ns,speculative=False):return dict(event=event,genre=4,accepted=True,speculative=speculative,instance_epoch=1,basis_epoch=basis,control_ns=ns,reason='test',update_count=0,theta_before=0,theta_after=0,omega_before=0,omega_after=0)
  r=authoritative_lifecycle([e('model_initialization',1,0),e('model_correction_trial',2,1,True),e('model_correction_commit',1,1),e('model_correction_commit',2,2),e('model_correction_commit',2,3)]);self.assertEqual(len(r['first_instances']),1);self.assertEqual(len(r['authoritative_reinitializations']),1);self.assertEqual(r['authoritative_reinitializations'][0]['control_ns'],2)
if __name__=='__main__':unittest.main()
