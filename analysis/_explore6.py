import glob, os
import numpy as np, pandas as pd
def wrap(a): return np.arctan2(np.sin(a),np.cos(a))
def angle_mean(a): return np.arctan2(np.sin(a).mean(),np.cos(a).mean())
files=sorted(glob.glob(r"build_artifacts/autoaim_live_*.csv"))
rows=[]
for f in files:
    name=os.path.basename(f); d=pd.read_csv(f)
    t=d["t"].to_numpy(float); yaw=d["yaw"].to_numpy(float); ref=d["ref_yaw"].to_numpy(float)
    ctrl=pd.to_numeric(d["ctrl"],errors="coerce").to_numpy(float)
    dx=d["dx"].to_numpy(float); dy=d["dy"].to_numpy(float)
    act=pd.to_numeric(d["out_active"],errors="coerce").to_numpy(float)>0.5
    trk=pd.to_numeric(d["aim_mode"],errors="coerce").to_numpy()==1
    m=np.isfinite(ctrl)&(ctrl>0.5)&np.isfinite(dx)&np.isfinite(dy)&act&trk
    if m.sum()<500: continue
    idx=np.where(m)[0]
    # require contiguous runs
    tt=t[idx]; yy=yaw[idx]; rr=wrap(ref[idx]-angle_mean(ref[idx]-yaw[idx]))
    # reference commanded rate (joint frame): use unwrapped ref & yaw
    ru=np.unwrap(ref[idx]); yu=np.unwrap(yy)
    ev=wrap(ref[idx]-yy)          # tracking error
    rate_ref=np.gradient(ru,tt)
    rate_yaw=np.gradient(yu,tt)
    # use 2s windows, require |rate| stable
    W=int(2.0*100)
    for s in range(0,len(tt)-W,W//2):
        r=rate_ref[s:s+W]; e=ev[s:s+W]
        if np.median(np.abs(r))<0.05: continue
        rows.append(dict(file=name,t0=float(tt[s]),med_rate=float(np.median(r)),med_er=float(np.median(e)),
                         med_abs_rate=float(np.median(np.abs(r))),med_abs_e=float(np.median(np.abs(e)))))
W=pd.DataFrame(rows)
W.to_csv("analysis/D_windows.csv",index=False)
print("window pairs:",len(W))
# bin by speed with sign preserved
Wp=W.copy()
for lo,hi in [(0.3,0.7),(0.7,1.5),(1.5,3.0),(3.0,20.)]:
    m=(Wp.med_abs_rate>=lo)&(Wp.med_abs_rate<hi)
    if m.sum()==0: continue
    g=Wp[m]
    print(f"  |w_ref| in [{lo},{hi}): n={m.sum():3d} med_abs_rate={g.med_abs_rate.median():5.2f} med|err|={g.med_abs_e.median()*1000:6.1f} mrad  p90={g.med_abs_e.quantile(.9)*1000:6.1f} mrad")
# signed regression g = e vs rate_ref on slow windows
m=Wp.med_abs_rate<1.5
x=Wp.loc[m,"med_rate"].to_numpy(); y=Wp.loc[m,"med_er"].to_numpy()
if len(x)>5:
    A=np.vstack([x,np.ones_like(x)]).T
    sol,*_=np.linalg.lstsq(A,y,rcond=None)
    print(f"signed fit e = {sol[0]:.4f}*w_ref + {sol[1]:.4f}   (|w_ref|<1.5, n={len(x)})")
m=Wp.med_abs_rate<0.7
x=Wp.loc[m,"med_rate"].to_numpy(); y=Wp.loc[m,"med_er"].to_numpy()
if len(x)>5:
    A=np.vstack([x,np.ones_like(x)]).T
    sol,*_=np.linalg.lstsq(A,y,rcond=None)
    print(f"signed fit e = {sol[0]:.4f}*w_ref + {sol[1]:.4f}   (|w_ref|<0.7, n={len(x)})")
