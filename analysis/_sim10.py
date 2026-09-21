import numpy as np
DT=0.0005;KPV=1.482;J=0.0325;Bv=0.25;ST=0.35
def sim(rate,T=6.0,kp=15.0,tau_max=1.0,vcap=3.0):
    n=int(T/DT);ref=0.0;y=0.0;v=0.0;es=[]
    for k in range(n):
        ref+=rate*DT;e=ref-y;es.append(e)
        vcmd=np.clip(kp*e,-vcap,vcap)
        tau=np.clip(KPV*(vcmd-v),-tau_max,tau_max)
        if abs(vcmd)>0.02 and abs(tau)>ST: net=tau-np.sign(vcmd)*ST
        elif abs(v)>1e-6: net=tau-np.sign(v)*min(ST,abs(tau))
        else: net=0.0
        v+=(net-Bv*v)/J*DT
        y+=v*DT
    a=int(3.0/DT);e=np.abs(np.array(es[a:]));return np.median(e),np.percentile(e,90)
cases=dict(base=dict(),kp20=dict(kp=20.0),T15=dict(tau_max=1.5),cap4=dict(vcap=4.0))
for rate in (0.5,1.0,2.0,3.0,4.0):
    b=sim(rate)
    line=f"rate={rate:4.1f}: base={b[0]*1000:7.1f}mrad"
    for k,kw in cases.items():
        if k=='base': continue
        r=sim(rate,**kw); line+=f" | {k}={r[0]*1000:7.1f}mrad({100*(1-r[0]/b[0]):+4.0f}%)"
    print(line)
