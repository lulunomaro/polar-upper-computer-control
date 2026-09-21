import numpy as np
DT=0.001;KP=15.0;KPV=1.482;J=0.0325;Bv=0.25;ST=0.35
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
        v+=(net-Bv*v)/J*DT
        if v*np.sign(vcmd)<0 and abs(vcmd)<0.05: v=0.0
        y+=v*DT
    a=int(1.5/DT); e=np.abs(np.array(es[a:])); return np.median(e),np.percentile(e,90),e.max()
print("rate   base(med,p90)      kp20            tau1.5           cap4             kp20+tau1.5")
for rate in (0.5,1.0,2.0,3.0,6.0):
    b=sim(rate,kp=15,tau_max=1.0,vcap=3.0)
    sA=sim(rate,kp=20,tau_max=1.0,vcap=3.0)
    sB=sim(rate,kp=15,tau_max=1.5,vcap=3.0)
    sC=sim(rate,kp=15,tau_max=1.0,vcap=4.0)
    sD=sim(rate,kp=20,tau_max=1.5,vcap=4.0)
    p=lambda x:100*(1-x[0]/b[0])
    print(f"{rate:4.1f}  {b[0]*1000:6.1f}/{b[1]*1000:6.1f}  {sA[0]*1000:6.1f}({p(sA):+4.0f}%)  {sB[0]*1000:6.1f}({p(sB):+4.0f}%)  {sC[0]*1000:6.1f}({p(sC):+4.0f}%)  {sD[0]*1000:6.1f}({p(sD):+4.0f}%)")
print()
for rate in (0.5,1.0,2.0):
    for nm,kw in (("base",{}),("kp20",dict(kp=20)),("tau1.5",dict(tau_max=1.5)),("cap4",dict(vcap=4.0))):
        if nm in ("kp20",): kw=dict(kp=20)
        if nm in ("tau1.5",): kw=dict(tau_max=1.5)
        if nm in ("cap4",): kw=dict(vcap=4.0)
        r=sim(rate,**kw); print(f"  rate={rate} {nm}: med={r[0]*1000:.1f} mrad p90={r[1]*1000:.1f} mrad")
