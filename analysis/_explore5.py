import glob, os, math, json
import numpy as np, pandas as pd
np.set_printoptions(precision=4,suppress=True)
FS=100.0
def wrap(a): return np.arctan2(np.sin(a),np.cos(a))
def angle_mean(a): return np.arctan2(np.sin(a).mean(),np.cos(a).mean())

out={}
files=sorted(glob.glob(r"build_artifacts/autoaim_live_*.csv"))
recs=[]; detail={}
for f in files:
    name=os.path.basename(f)
    d=pd.read_csv(f)
    t=d["t"].to_numpy(float)
    yaw=d["yaw"].to_numpy(float); ref=d["ref_yaw"].to_numpy(float)
    ey=d["err_ref_yaw"].to_numpy(float)
    yv=d["yaw_vel"].to_numpy(float)
    dx=d["dx"].to_numpy(float); dy=d["dy"].to_numpy(float)
    ctrl=pd.to_numeric(d["ctrl"],errors="coerce").to_numpy(float)
    act=pd.to_numeric(d["out_active"],errors="coerce").to_numpy(float)>0.5
    trk=pd.to_numeric(d["aim_mode"],errors="coerce").to_numpy()==1
    valid=np.isfinite(ctrl)&(ctrl>0.5)&np.isfinite(dx)&np.isfinite(dy)
    m=valid&act&trk
    if m.sum()<150: 
        continue
    idx=np.where(m)[0]
    tt=t[idx]; w=wrap(np.arctan2(dy[idx],dx[idx]))
    # slew rate of reference over the tracking samples (per-second)
    rr=np.gradient(ref[idx],tt)
    wrate=np.gradient(np.unwrap(w),tt)
    # AC-coupled pointing error: reference-to-yaw (logged), offset removed
    e_ref_yaw=wrap(ref[idx]-yaw[idx])
    e_ac=wrap(e_ref_yaw-angle_mean(e_ref_yaw))
    # error between target(world) and reference, slew-caused
    # use analytic prediction: reference follows target through 1st-order rate limiter
    ww=np.unwrap(w)
    off=angle_mean(w - np.unwrap(ref[idx]))
    r_u=np.unwrap(ref[idx])
    e_targ=wrap(w - (r_u+off))     # residual after aligning
    e_targ=wrap(e_targ-angle_mean(e_targ))
    # world-yaw rate (target motion) in the world frame
    wrate_u=np.gradient(ww,tt)
    # jitter: residual after removing a 2nd-order Savitzky-Golay-ish smooth (9-sample moving poly2)
    def savgol(x,win=11,order=2):
        n=len(x); y=x.copy()
        half=win//2
        X=np.vstack([np.arange(-half,half+1)**k for k in range(order+1)]).T
        P=np.linalg.pinv(X)
        for i in range(half,n-half):
            y[i]=float(P@x[i-half:i+half+1])[0] if False else float((P[0]@x[i-half:i+half+1]))
        return y
    ws=savgol(w,11,2)
    jit=wrap(w-ws)
    # rates: target rate as smoothed world rate; ref rate as slew-limited rate
    recs.append(dict(file=name,n=int(m.sum()),dur=float(tt[-1]-tt[0]),
        tgt_rate_med=float(np.median(np.abs(wrate_u))),tgt_rate_p90=float(np.percentile(np.abs(wrate_u),90)),
        ref_rate_med=float(np.median(np.abs(rr))),ref_rate_p90=float(np.percentile(np.abs(rr),90)),
        yaw_rate_med=float(np.median(np.abs(yv[idx]))),yaw_rate_p90=float(np.percentile(np.abs(yv[idx]),90)),
        jit_med=float(np.median(np.abs(jit))),jit_p90=float(np.percentile(np.abs(jit),90)),
        e_yaw_med=float(np.median(np.abs(e_ac))),e_yaw_p90=float(np.percentile(np.abs(e_ac),90)),e_yaw_rms=float(np.sqrt((e_ac**2).mean())),
        e_targ_med=float(np.median(np.abs(e_targ))),e_targ_p90=float(np.percentile(np.abs(e_targ),90)),
        corr_wr=float(np.corrcoef(ww,r_u)[0,1])))
    detail[name]=dict(tt=tt,yaw=yaw[idx],ref=ref[idx],ey=ey[idx],yv=yv[idx],w=ww,r_u=r_u,wrate=wrate_u,rr=rr,jit=jit,e_ac=e_ac,e_targ=e_targ)
R=pd.DataFrame(recs)
R.to_csv("analysis/D_summary_runs.csv",index=False)
print(R.to_string(index=False,float_format=lambda x:f"{x:8.4f}"))
