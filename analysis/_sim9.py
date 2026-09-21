import numpy as np
DT=0.0005;KPV=1.482;J=0.0325;Bv=0.57;ST=0.35
def sim(rate,T=6.0,kp=15.0,tau_max=1.0,vcap=3.0,integ=False):
    n=int(T/DT);ref=0.0;y=0.0;v=0.0;es=[];I=0.0
    for k in range(n):
        ref+=rate*DT;e=ref-y;es.append(e)
        if integ: I+=0.008*e*DT; I=np.clip(I,-0.1,0.1)
        vcmd=np.clip(kp*e+I,-vcap,vcap)
        tau=np.clip(KPV*(vcmd-v),-tau_max,tau_max)
        if abs(vcmd)>0.02 and abs(tau)>ST: net=tau-np.sign(vcmd)*ST
        elif abs(v)>1e-6: net=tau-np.sign(v)*min(ST,abs(tau))
        else: net=0.0
        v+=(net-Bv*v)/J*DT
        y+=v*DT
    a=int(3.0/DT);e=np.abs(np.array(es[a:]));return np.median(e),np.percentile(e,90)
cases=dict(base=dict(),kp20=dict(kp=20.0),T15=dict(tau_max=1.5),cap4=dict(vcap=4.0),kp20_T15=dict(kp=20.0,tau_max=1.5))
print("rate  "+"  ".join(f"{k:>10}" for k in cases))
tab={}
for rate in (0.5,1.0,2.0,3.0,4.0,6.0):
    res={}
    for k,kw in cases.items(): res[k]=sim(rate,**kw)
    b=res['base'][0]
    tab[rate]=res
    print(f"{rate:4.1f}  "+"  ".join(f"{res[k][0]*1000:6.1f}m({100*(1-res[k][0]/b):+4.0f}%)" for k in cases))
print()
for rate in (0.5,1.0,2.0):
    print(f"--- ref/target rate {rate} rad/s ---")
    for k in cases:
        m,p=tab[rate][k]; print(f"   {k:9s} med={m*1000:6.1f} mrad p90={p*1000:6.1f} mrad  improvement={100*(1-m/tab[rate]['base'][0]):+5.1f}%")
# verify simulated base at 1 rad/s vs measured 0.095
print("\nmodel base vs measured median tracking error:")
for rate,meas in ((1.0,0.095),(2.0,0.185)):
    m,_=sim(rate); print(f"  rate={rate}: sim={m*1000:.1f} mrad measured_median~{meas*1000:.0f} mrad")
