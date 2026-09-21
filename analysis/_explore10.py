import glob, os
import numpy as np, pandas as pd
def wrap(a): return np.arctan2(np.sin(a),np.cos(a))
files=sorted(glob.glob(r"build_artifacts/autoaim_live_*.csv"))
for f in files:
    name=os.path.basename(f); d=pd.read_csv(f)
    t=d["t"].to_numpy(float); yy=d["yaw"].to_numpy(float); ref=d["ref_yaw"].to_numpy(float)
    ctrl=pd.to_numeric(d["ctrl"],errors="coerce").to_numpy(float)
    act=pd.to_numeric(d["out_active"],errors="coerce").to_numpy(float)>0.5
    trk=pd.to_numeric(d["aim_mode"],errors="coerce").to_numpy()==1
    m=np.isfinite(ctrl)&(ctrl>0.5)&act&trk
    idx=np.where(m)[0]
    for sg in np.split(idx,np.where(np.diff(idx)>1)[0]+1):
        if len(sg)<400: continue
        tt=t[sg]
        dt=np.median(np.diff(tt))
        # residual (nonlinear) part: subtract best-fit LTI FIR (30 taps) predicted from ref history
        rr=np.unwrap(ref[sg]); y=np.unwrap(yy[sg])
        A=np.vstack([tt-tt.mean(),np.ones_like(tt)]).T
        rr=rr-A@np.linalg.lstsq(A,rr,rcond=None)[0]; y=y-A@np.linalg.lstsq(A,y,rcond=None)[0]
        L=40
        X=np.zeros((len(rr)-L,L+1)); Y=np.zeros(len(rr)-L)
        for i in range(L,len(rr)):
            X[i-L]=np.r_[rr[i-L:i+1]]
            Y[i-L]=y[i]
        th,*_=np.linalg.lstsq(X,Y,rcond=None)
        pred=X@th; res=Y-pred
        vcmd=15*np.abs(res)
        vy=np.abs(np.gradient(y,tt)[L:])
        sat=(vcmd>3.0)
        # acceleration during saturated high-velocity-tracking periods
        aa=np.gradient(np.gradient(y,tt),tt)[L:]
        sel=sat&(vy>0.3)
        print(f"{name} t0={tt[0]:6.1f} n={len(sg)} res_std={res.std():.3f} |vcmd|p90={np.percentile(vcmd,90):5.2f} frac>3={sat.mean():4.2f} | accel p90(sel)={np.percentile(np.abs(aa[sel]),90) if sel.sum()>5 else float('nan'):6.1f} rad/s2  vy p90={np.percentile(vy,90):5.2f}")
