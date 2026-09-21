import numpy as np
DT=0.001;KPV=1.482;J=0.0325;Bv=0.25;ST=0.35
def sim(rate,T=5.0,kp=15.0,tau_max=1.0,vcap=3.0,ret=False):
    n=int(T/DT);ref=0.0;y=0.0;v=0.0;es=[];vs=[];taus=[];ts=[]
    for k in range(n):
        ref+=rate*DT;e=ref-y
        vcmd=np.clip(kp*e,-vcap,vcap)
        tau=np.clip(KPV*(vcmd-v),-tau_max,tau_max)
        if abs(vcmd)>0.02 and abs(tau)>ST: net=tau-np.sign(vcmd)*ST
        elif abs(v)>1e-6: net=tau-np.sign(v)*min(ST,abs(tau))
        else: net=0.0
        v+=(net-Bv*v)/J*DT
        y+=v*DT; es.append(e);vs.append(v);taus.append(tau);ts.append(k*DT)
    if ret: return np.array(ts),np.array(es),np.array(vs),np.array(taus)
    a=int(2.0/DT);e=np.abs(np.array(es[a:]));return np.median(e),np.percentile(e,90)
for rate in (0.5,1.0,2.0):
    t,e,v,tau=sim(rate,ret=True)
    for tt in (2.0,3.0,4.0,4.9):
        i=int(tt/DT); print(f"rate={rate} t={tt}: e={e[i]*1000:7.1f}mrad v={v[i]:5.3f} tau={tau[i]:5.3f}")
    print(f"   steady med|e|(2-5s)={np.median(np.abs(e[int(2/DT):]))*1000:.1f} mrad ; final e={e[-1]*1000:.1f}")
