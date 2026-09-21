import numpy as np
DT=0.001;KP=15.0;KPV=1.482;J=0.0325;B=0.25;ST=0.35
def sim(rate,T=3.0,kp=15.0,tau_max=1.0,vcap=3.0,ff=0.0):
    n=int(T/DT); ref=0.0;y=0.0;v=0.0;es=[]
    for k in range(n):
        ref+=rate*DT
        e=ref-y; es.append(e)
        vcmd=np.clip(kp*e+ff*rate,-vcap,vcap)
        tau=np.clip(KPV*(vcmd-v),-tau_max,tau_max)
        if abs(vcmd)>0.02 and abs(tau)>ST: net=tau-np.sign(vcmd)*ST
        elif abs(v)>1e-6: net=tau-np.sign(v)*min(ST,abs(tau))
        else: net=0.0
        v+=(net-B*v)/J*DT
        if v*np.sign(vcmd)<0 and abs(vcmd)<0.05: v=0.0
        y+=v*DT
    a=int(1.5/DT); e=np.array(es[a:]); return np.median(np.abs(e)),np.percentile(np.abs(e),90),np.abs(e).max()
base={}
for rate in (0.5,1.0,2.0,3.0,6.0):
    b=sim(rate,kp=15,tau_max=1.0,vcap=3.0); base[rate]=b
    A=sim(rate,kp=20,tau_max=1.0,vcap=3.0)
    B=sim(rate,kp=15,tau_max=1.5,vcap=3.0)
    C=sim(rate,kp=15,tau_max=1.0,vcap=4.0)
    D=sim(rate,kp=20,tau_max=1.5,vcap=4.0)
    def pct(x): return 100*(1-x[0]/b[0])
    print(f"rate={rate:4.1f} base med={b[0]*1000:6.1f}mrad p90={b[1]*1000:6.1f} max={b[2]:.3f} | kp20 {A[0]*1000:6.1f}({pct(A):+5.0f}%) | T1.5 {B[0]*1000:6.1f}({pct(B):+5.0f}%) | cap4 {C[0]*1000:6.1f}({pct(C):+5.0f}%) | all {D[0]*1000:6.1f}({pct(D):+5.0f}%)")
