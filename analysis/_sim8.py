import numpy as np, pandas as pd
segs=np.load("analysis/_segcache.npy",allow_pickle=True)
rows=[]
for s in segs:
    v=np.gradient(s['y'],s['t']); rr=np.gradient(s['r'],s['t'])
    e=s['r']-s['y']
    vcmd=np.median(np.abs(15*e))
    tau_need=np.median(np.abs(1.482*(15*e)-v))
    rows.append((s['name'],s['t0'],np.median(rr),np.median(v),vcmd,tau_need))
D=pd.DataFrame(rows,columns=['file','t0','med_ref_rate','med_yaw_rate','med_vcmd','med_tau_need'])
print(D.to_string(index=False,float_format=lambda x:f"{x:.3f}"))
print()
for name in ("autoaim_live_20260922_round8_ff.csv","autoaim_live_20260922_round4.csv","autoaim_live_20260922_round5.csv"):
    for seg in [x for x in segs if x['name']==name]:
        v=np.gradient(seg['y'],seg['t']); rr=np.gradient(seg['r'],seg['t']); e=seg['r']-seg['y']
        A=np.vstack([rr,np.ones_like(rr)]).T
        a1=np.linalg.lstsq(A,e,rcond=None)[0]; a2=np.linalg.lstsq(A,v,rcond=None)[0]
        print(f"{name} t0={seg['t0']:.1f} e={a1[0]:+.4f}*rr{a1[1]:+.4f}  yaw_rate={a2[0]:+.3f}*rr{a2[1]:+.3f}  corr(r,y)={np.corrcoef(seg['r'],seg['y'])[0,1]:.4f}")
