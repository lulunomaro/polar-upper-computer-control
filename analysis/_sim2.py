import numpy as np
DT=0.001;T=2.0;KP=15.0;KPV=1.482;TAUR=1.0;J=0.0325;B=0.25;ST=0.35
n=int(T/DT);r=0.0;y=0.0;v=0.0;out=[]
for k in range(n):
    r+=1.0*DT
    e=r-y
    vcmd=np.clip(KP*e,-3,3)
    tau=KPV*(vcmd-v)
    tau=np.clip(tau,-TAUR,TAUR)
    tau_net=tau
    if abs(vcmd)>0.02 and abs(tau)>ST: tau_net=tau-np.sign(vcmd)*ST
    elif abs(v)>1e-6: tau_net=tau-np.sign(v)*min(ST,abs(tau))
    else: tau_net=0.0
    vdot=(tau_net-B*v)/J
    v+=vdot*DT; y+=v*DT
    if k%20000==0 and k>0: print(f"k={k} t={k*DT:.1f} r={r:.3f} y={y:.3f} e={e:.4f} vcmd={vcmd:.3f} v={v:.4f} tau={tau:.3f} net={tau_net:.3f}")
print("final",r,y,e,v)
