import numpy as np
DT=0.001;KPV=1.482;J=0.0325;Bv=0.25;ST=0.35
def sim(rate,T=4.0,kp=15.0,tau_max=1.0,vcap=3.0):
    n=int(T/DT); ref=0.0;y=0.0;v=0.0;es=[]
    for k in range(n):
        ref+=rate*DT
        e=ref-y; es.append(e)
        vcmd=np.clip(kp*e,-vcap,vcap)
        tau=np.clip(KPV*(vcmd-v),-tau_max,tau_max)
        if abs(vcmd)>0.02 and abs(tau)>ST: net=tau-np.sign(vcmd)*ST
        elif abs(v)>1e-6: net=tau-np.sign(v)*min(ST,abs(tau))
        else: net=0.0
        v+=(net-Bv*v)/J*DT
        if v*np.sign(vcmd)<0 and abs(vcmd)<0.05: v=0.0
        y+=v*DT
    a=int(2.0/DT); e=np.abs(np.array(es[a:])); return np.median(e),np.percentile(e,90),np.abs(np.array(es)).max()
print(f"{'rate':>5} {'base_med':>9} {'base_p90':>9} | {'kp20':>8} {'%':>4} | {'T1.5':>8} {'%':>4} | {'cap4':>8} {'%':>4} | {'kp20+T1.5+cap4':>15}")
for rate in (0.5,1.0,2.0,3.0,4.0,6.0):
    b=sim(rate);A=sim(rate,kp=20);B=sim(rate,tau_max=1.5);C=sim(rate,vcap=4.0);D=sim(rate,kp=20,tau_max=1.5,vcap=4.0)
    p=lambda x:100*(1-x[0]/b[0]) if b[0]>0 else 0
    print(f"{rate:5.1f} {b[0]*1000:8.1f}m {b[1]*1000:8.1f}m | {A[0]*1000:7.1f}m {p(A):+4.0f} | {B[0]*1000:7.1f}m {p(B):+4.0f} | {C[0]*1000:7.1f}m {p(C):+4.0f} | {D[0]*1000:7.1f}m {p(D):+5.0f}")
