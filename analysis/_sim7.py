import numpy as np, pandas as pd, glob, os
segs=np.load("analysis/_segcache.npy",allow_pickle=True)
rows=[]
for s in segs:
    v=np.gradient(s['y'],s['t']); rr=np.gradient(s['r'],s['t'])
    rows.append((s['name'],s['t0'],np.median(rr),np.median(v),np.median(np.abs(15*(s['r']-s['y']))),np.median(np.abs(1.482*(15*(s['r']-s['y']))-v)))
D=pd.DataFrame(rows,columns=['file','t0','med_ref_rate','med_yaw_rate','med_vcmd','med_tau_need_above_vel'])
print(D.to_string(index=False,float_format=lambda x:f"{x:.3f}"))
# recompute over a long steady window of the best runs: reference rate vs yaw velocity and lag
for name in ("autoaim_live_20260922_round8_ff.csv","autoaim_live_20260922_round4.csv","autoaim_live_20260922_round5.csv"):
    s=[x for x in segs if x['name']==name]
    for seg in s:
        v=np.gradient(seg['y'],seg['t']); rr=np.gradient(seg['r'],seg['t'])
        e=seg['r']-seg['y']
        # linear fit e vs ref rate and yaw rate vs ref rate
        A=np.vstack([rr,np.ones_like(rr)]).T
        a1=np.linalg.lstsq(A,e,rcond=None)[0]; a2=np.linalg.lstsq(A,v,rcond=None)[0]
        print(f"{name} t0={seg['t0']:.1f} e={a1[0]:.4f}*rr{a1[1]:+.4f}  yaw_rate={a2[0]:.3f}*rr{a2[1]:+.3f}  corr={np.corrcoef(seg['r'],seg['y'])[0,1]:.4f}")
