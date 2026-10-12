"""Bounded causal research predictor. No truth, scenario name or future samples."""
from dataclasses import dataclass
import math, sys
MAX_SAMPLES=32
MAX_FITS=5
MAX_OMEGA=8*math.pi
MAX_GAP_NS=125_000_000
EPS=sys.float_info.epsilon
@dataclass(frozen=True)
class Sample:
    ns:int
    raw:float
    phase:float
    omega:float

def qr3(rows,values):
    """Householder QR for n<=32, exactly three columns, no normal equations."""
    if len(rows)<4 or len(rows)>MAX_SAMPLES:return None
    a=[list(x) for x in rows];b=list(values);scale=math.sqrt(math.fsum(x*x for row in a for x in row))
    for k in range(3):
        v=[a[i][k] for i in range(k,len(a))];norm=math.sqrt(math.fsum(x*x for x in v))
        if not math.isfinite(norm) or norm<=MAX_SAMPLES*EPS*scale:return None
        v[0]+=math.copysign(norm,v[0]);vv=math.fsum(x*x for x in v)
        if vv<=0:return None
        for j in range(k,3):
            s=2*math.fsum(v[ii]*a[i][j] for ii,i in enumerate(range(k,len(a))))/vv
            for ii,i in enumerate(range(k,len(a))):a[i][j]-=s*v[ii]
        s=2*math.fsum(v[ii]*b[i] for ii,i in enumerate(range(k,len(a))))/vv
        for ii,i in enumerate(range(k,len(a))):b[i]-=s*v[ii]
    x=[0.0]*3
    for k in range(2,-1,-1):
        if abs(a[k][k])<=MAX_SAMPLES*EPS*scale:return None
        x[k]=(b[k]-math.fsum(a[k][j]*x[j] for j in range(k+1,3)))/a[k][k]
    return x if all(math.isfinite(y) for y in x) else None

class CausalPhase:
    def __init__(self):self.samples=[];self.tokens=None;self.last_event='empty';self.pending=[];self.completed=[];self.cache={}
    def _clear(self):self.samples=[];self.pending=[];self.completed=[];self.cache={}
    def push(self,ns,phase,omega,*,generation,basis,topology):
        if type(ns)is not int or not all(math.isfinite(x) for x in (phase,omega)):
            self._clear();self.last_event='invalid_sample';return False
        self.last_event='accepted'
        tokens=(generation,basis,topology)
        if self.tokens!=tokens:self._clear();self.tokens=tokens;self.last_event='lifecycle_reset'
        if self.samples:
            last=self.samples[-1]
            if ns<last.ns:self.last_event='late_rejected';return False
            if ns==last.ns:
                self.last_event='duplicate' if phase==last.raw and omega==last.omega else 'conflicting_duplicate_rejected';return False
            if ns-last.ns>MAX_GAP_NS:self._clear();self.last_event='gap_reset'
        p=phase if not self.samples else self.samples[-1].phase+math.remainder(phase-self.samples[-1].raw,2*math.pi)
        # Resolve only forecasts that were actually emitted in the past. Both
        # interpolation endpoints are now observed; no target truth is accessed.
        if self.samples:
            previous=self.samples[-1];remaining=[]
            for issued in self.pending:
                if issued['target_ns']<=ns:
                    fraction=(issued['target_ns']-previous.ns)/(ns-previous.ns)
                    if not 0.0<=fraction<=1.0:raise AssertionError('Noncausal validation bracket')
                    observed=previous.phase+fraction*(p-previous.phase)
                    self.completed.append({**issued,'available_ns':ns,'left_ns':previous.ns,'right_ns':ns,'observed_phase':observed,'quad_error':math.remainder(issued['quad']-observed,2*math.pi),'cv_error':math.remainder(issued['cv']-observed,2*math.pi)})
                else:remaining.append(issued)
            self.pending=remaining;self.completed=self.completed[-MAX_SAMPLES:]
        self.samples.append(Sample(ns,phase,p,omega));self.samples=self.samples[-MAX_SAMPLES:];self.cache={}
        if self.last_event not in ('lifecycle_reset','gap_reset'):self.last_event='accepted'
        return True
    def _fit(self,end,h):
        origin=self.samples[end];first=end
        while first>0 and (origin.ns-self.samples[first].ns)/1e9<h:first-=1
        chosen=self.samples[first:end+1]
        if len(chosen)<4 or (origin.ns-chosen[0].ns)/1e9<h:return None
        u=[(s.ns-origin.ns)/1e9/h for s in chosen]
        c=qr3([[1,t,t*t] for t in u],[s.phase-origin.phase for s in chosen])
        if c is None:return None
        return c
    def forecast(self,h):
        result={'choice':'cv','reason':'insufficient_history','fits':0,'history':len(self.samples),'phase':None,'proposed_phase':None,'validation_pairs':[]}
        if not self.samples:return result
        now=self.samples[-1]
        if not math.isfinite(h) or h<=0:result['reason']='invalid_horizon';return result
        hns=round(h*1e9) if h<1e100 else 0
        if hns<=0:result['reason']='invalid_horizon_resolution';return result
        h=hns/1e9
        cv=now.phase+now.omega*h
        if not math.isfinite(cv):result['reason']='nonfinite_cv';return result
        result['phase']=cv
        result['fits']+=1;c=self._fit(len(self.samples)-1,h)
        if c is None:return result
        proposed=now.phase+c[1]+c[2];result['proposed_phase']=proposed;result['fit_rate']=c[1]/h;result['fit_acceleration']=2*c[2]/h**2
        hns=round(h*1e9)
        if hns<=0:result['reason']='subnanosecond_horizon';return result
        result['validation_pairs']=[x.copy() for x in self.completed if x['horizon_ns']==hns][-4:]
        key=(now.ns,hns)
        if not any((x['origin_ns'],x['horizon_ns'])==key for x in self.pending):
            self.pending.append({'origin_ns':now.ns,'target_ns':now.ns+hns,'horizon_ns':hns,'quad':proposed,'cv':cv})
            self.pending=self.pending[-MAX_SAMPLES:]
        pairs=result['validation_pairs']
        if len(pairs)<4:result['reason']='insufficient_past_validation';return result
        q=math.fsum(p['quad_error']**2 for p in pairs);v=math.fsum(p['cv_error']**2 for p in pairs);result['quad_sse']=q;result['cv_sse']=v
        if q<v:
            result.update(choice='quadratic',reason='past_horizon_error_lower',phase=proposed)
        else:result['reason']='cv_past_validation_preferred'
        return result
