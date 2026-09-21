import glob, os
import numpy as np, pandas as pd
def wrap(a): return np.arctan2(np.sin(a),np.cos(a))
def angle_mean(a): return np.arctan2(np.sin(a).mean(),np.cos(a).mean())
files=sorted(glob.glob(r"build_artifacts/autoaim_live_*.csv"))
allrows=[]
for f in files:
    name=os.path.basename(f); d=pd.read_csv(f)
    t=d["t"].to_numpy(float); yaw=d["yaw"].to_numpy(float); ref=d["ref_yaw"].to_numpy(float)
    ctrl=pd.to_numeric(d["ctrl"],errors="coerce").to_numpy(float)
    act=pd.to_numeric(d["out_active"],errors="coerce").to_numpy(float)>0.5
    trk=pd.to_numeric(d["aim_mode"],errors="coerce").to_numpy()==1
    m=np.isfinite(ctrl)&(ctrl>0.5)&act&trk
    if m.sum()<500: continue
    idx=np.where(m)[0]
    # contiguous segments
    brk=np.where(np.diff(idx)>1)[0]
    segs=np.split(idx,brk+1)
    for sg in segs:
        if len(sg)<400: continue
        tt=t[sg]; rr=np.unwrap(ref[sg]); yy=np.unwrap(yaw[sg])
        # detrend both linearly (remove constant rate) to keep identification on the tracking band
        tt0=tt-tt.mean()
        A=np.vstack([tt0,np.ones_like(tt0)]).T
        rr=rr-A@np.linalg.lstsq(A,rr,rcond=None)[0]
        yy=yy-A@np.linalg.lstsq(A,yy,rcond=None)[0]
        if rr.std()<0.05: continue
        fs=1.0/np.median(np.diff(tt))
        # ARX: y[k] = a1 y[k-1] + b1 r[k-1] + b2 r[k-2]  (2nd order with input delay 1)
        for nlag in (2,3):
            n=nlag
            Y=yy[n:]; 
            cols=[yy[n-1:-1], rr[n-1:-1]]
            if nlag==3: cols.append(rr[n-2:-2])
            X=np.vstack(cols).T
            th,*_=np.linalg.lstsq(X,Y,rcond=None)
            pred=X@th
            fit=1-((Y-pred)**2).sum()/((Y-Y.mean())**2).sum()
            allrows.append(dict(file=name,seg0=float(tt[0]),n=len(sg),fs=fs,order=nlag,
                                coef=",".join(f"{v:.5f}" for v in th),fit=float(fit)))
A=pd.DataFrame(allrows)
A.to_csv("analysis/D_arx.csv",index=False)
print(A.to_string(index=False,float_format=lambda x:f"{x:.4f}"))
