import sys,math,unittest,random,copy
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));from causal_phase import CausalPhase,qr3,MAX_SAMPLES
class Tests(unittest.TestCase):
 def put(self,p,n,theta,omega,g=0,b=0,t=0):return p.push(n,math.remainder(theta,2*math.pi),omega,generation=g,basis=b,topology=t)
 def test_qr_exact_quadratic(self):
  xs=[-1+i/10 for i in range(11)];c=qr3([[1,x,x*x] for x in xs],[2-3*x+4*x*x for x in xs]);self.assertLess(max(abs(x-y) for x,y in zip(c,[2,-3,4])),1e-12)
 def test_rank_fallback(self):self.assertIsNone(qr3([[1,0,0]]*4,[0]*4))
 def test_nonfinite_qr(self):self.assertIsNone(qr3([[1,float('nan'),0]]*4,[0]*4))
 def test_constant_wraps(self):
  p=CausalPhase()
  for i in range(200):
   t=i*.025;self.put(p,i*25000000,2+12*t,12);r=p.forecast(.2);self.assertAlmostEqual(math.remainder(r['phase']-(2+12*(t+.2)),2*math.pi),0,places=10)
 def test_acceleration_recovery(self):
  p=CausalPhase();chosen=0
  for i in range(100):
   t=i*.025;theta=.3+2*t+.5*1.5*t*t;self.put(p,i*25000000,theta,2+1.5*t);r=p.forecast(.2)
   if r['choice']=='quadratic':self.assertAlmostEqual(r['phase'],.3+2*(t+.2)+.75*(t+.2)**2,places=9);chosen+=1
  self.assertGreater(chosen,60)
 def test_duplicate_control_does_not_train(self):
  p=CausalPhase();self.put(p,0,0,2)
  for _ in range(100):self.assertFalse(self.put(p,0,0,2));p.forecast(.2)
  self.assertEqual(len(p.samples),1)
 def test_conflict_and_late_unchanged(self):
  p=CausalPhase();self.put(p,100,1,2);before=copy.deepcopy(p.samples);self.assertFalse(self.put(p,100,1.1,2));self.assertFalse(self.put(p,99,1,2));self.assertEqual(p.samples,before)
 def test_all_lifecycle_tokens_reset(self):
  for kw in ['generation','basis','topology']:
   p=CausalPhase()
   for i in range(30):self.put(p,i*25000000,i*.05,2);p.forecast(.1)
   tokens=dict(generation=0,basis=0,topology=0);tokens[kw]=1;p.push(750000000,1.5+math.pi/2,2,**tokens);self.assertEqual(len(p.samples),1);self.assertFalse(p.pending);self.assertFalse(p.completed);self.assertEqual(p.forecast(.1)['choice'],'cv')
 def test_gap_clear(self):
  p=CausalPhase();self.put(p,0,0,1);self.put(p,125000001,0,1);self.assertEqual(len(p.samples),1);self.assertEqual(p.last_event,'gap_reset')
 def test_limits(self):
  p=CausalPhase()
  for i in range(300):
   self.put(p,i*25000000,i*.1,4)
   for h in [.1,.2,.3]:r=p.forecast(h);self.assertLessEqual(r['fits'],5)
   self.assertLessEqual(len(p.samples),32);self.assertLessEqual(len(p.pending),32);self.assertLessEqual(len(p.completed),32)
 def test_exact_horizon_matching(self):
  p=CausalPhase()
  for i in range(60):self.put(p,i*25000000,i*.025,1);p.forecast(.1)
  r=p.forecast(.100000001);self.assertEqual(r['validation_pairs'],[]);self.assertEqual(r['choice'],'cv')
 def test_issued_predictions_are_immutable(self):
  p=CausalPhase()
  for i in range(30):self.put(p,i*25000000,i*.05,2);p.forecast(.2)
  old=copy.deepcopy(p.pending);self.put(p,750000000,1.501,2.1)
  for x in old:
   match=next(v for v in p.pending+p.completed if v['origin_ns']==x['origin_ns'] and v['horizon_ns']==x['horizon_ns'])
   for k,v in x.items():self.assertEqual(match[k],v)
 def test_future_poison_prefix_invariance(self):
  def run(poison):
   p=CausalPhase();out=[]
   for i in range(70):
    phase=i*.03+(10 if poison and i>40 else 0);self.put(p,i*25000000,phase,1.2);out.append(p.forecast(.15))
   return out
  self.assertEqual(run(False)[:41],run(True)[:41])
 def test_large_timestamps(self):
  a=CausalPhase();b=CausalPhase()
  for i in range(50):
   self.put(a,i*25000000,i*.03,1.2);self.put(b,10**18+i*25000000,i*.03,1.2);self.assertEqual(a.forecast(.1)['phase'],b.forecast(.1)['phase'])
 def test_invalid_and_short_history(self):
  p=CausalPhase();self.assertIsNone(p.forecast(.1)['phase']);self.put(p,0,1,2);self.assertEqual(p.forecast(.2)['phase'],1.4);self.assertIsNone(p.forecast(float('nan'))['phase']);self.assertFalse(p.push(1,float('nan'),2,generation=0,basis=0,topology=0));self.assertFalse(p.samples)
 def test_observed_validation_only(self):
  p=CausalPhase()
  for i in range(100):
   ns=i*25000000;self.put(p,ns,i*.02,0.8);r=p.forecast(.113)
   for x in r['validation_pairs']:self.assertLessEqual(x['right_ns'],ns);self.assertLessEqual(x['left_ns'],x['target_ns']);self.assertGreaterEqual(x['right_ns'],x['target_ns']);self.assertLess(x['origin_ns'],x['target_ns'])
if __name__=='__main__':unittest.main()
