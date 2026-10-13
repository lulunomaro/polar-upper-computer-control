import unittest
import analyze_rev03 as a
class Tests(unittest.TestCase):
 def armor(self):return dict(id=4,color=2,shape=1,confidence=.9,corners=[[0.,0.],[2.,0.],[2.,1.],[0.,1.]],center=[1.,.5])
 def test_signed_zero(self):self.assertFalse(a.exact(0.,-0.))
 def test_bool_not_int(self):self.assertFalse(a.exact(True,1))
 def test_nested(self):self.assertTrue(a.exact({'p':[1.,2.]},{'p':[1.,2.]}))
 def test_empty(self):self.assertEqual(a.stat([None]),{'n':0})
 def test_stat(self):self.assertEqual(a.stat([0.,4.])['mean'],2.)
 def test_pixel_zero(self):self.assertEqual(a.pixel([self.armor()],[self.armor()])['mean_point_displacement_px'],0.)
 def test_pixel_height(self):
  b=self.armor();b['corners'][2][1]=2.;b['corners'][3][1]=2.;self.assertEqual(a.pixel([self.armor()],[b])['mean_relative_height_change'],1.)
 def test_metadata(self):
  b=self.armor();b['id']=3
  with self.assertRaises(ValueError):a.pixel([self.armor()],[b])
 def test_missing(self):
  with self.assertRaises(ValueError):a.pixel([self.armor()],[])
class GenreTests(unittest.TestCase):
 def test_target_only(self):
  e={'event':{1:[{'genre':3,'omega':2.},{'genre':4,'omega':1.}]}}
  self.assertEqual(a.one(e,'event',1,genre=4)['omega'],1.)
 def test_non_target_missing(self):self.assertIsNone(a.one({'event':{1:[{'genre':3}]}},'event',1,genre=4))
 def test_duplicate_target(self):
  with self.assertRaises(ValueError):a.one({'event':{1:[{'genre':4},{'genre':4}]}},'event',1,genre=4)
class InitGenreTests(unittest.TestCase):
 def test_init_genre_keys(self):
  c={'all_initializations':[{'genre':3,'control_ns':1},{'genre':4,'control_ns':2}],'all_committed_resets':[{'genre':4,'control_ns':3}]};self.assertEqual(a.initializations_by_genre(c),{3:{1},4:{2,3}})
 def test_empty_inits(self):self.assertEqual(a.initializations_by_genre({'all_initializations':[],'all_committed_resets':[]}),{})
if __name__=='__main__':unittest.main()
