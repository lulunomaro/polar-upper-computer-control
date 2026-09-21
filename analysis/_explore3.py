import glob, os
import numpy as np, pandas as pd
np.set_printoptions(precision=3,suppress=True)
files=sorted(glob.glob(r"build_artifacts/autoaim_live_*.csv"))
for f in files:
    d=pd.read_csv(f)
    ctrl=pd.to_numeric(d["ctrl"],errors="coerce").to_numpy()
    valid=np.isfinite(ctrl)&(ctrl>0.5)
    # blocks of 3s: report median |d yaww/dt|, median |d ref/dt|, median |d yaw/dt|
    t=d["t"].to_numpy(); ref=d["ref_yaw"].to_numpy(); yaw=d["yaw"].to_numpy()
    dx=d["dx"].to_numpy(); dy=d["dy"].to_numpy()
    wy=np.arctan2(dy,dx)
    print("=====",os.path.basename(f))
    for a in np.arange(0,t[-1]-2.9,3.0):
        m=(t>=a)&(t<a+3.0)&valid
        if m.sum()<50: continue
        tt=t[m]; r=ref[m]; y=yaw[m]; w=np.unwrap(wy[m])
        # unwrap ref and yaw using local continuity but also match to w
        ru=np.unwrap(r); yu=np.unwrap(y)
        wr=np.median(np.abs(np.gradient(ru,tt)))
        wyv=np.median(np.abs(np.gradient(w,tt)))
        yv=np.median(np.abs(np.gradient(yu,tt)))
        # alignment offsets
        offr=np.arctan2(np.sin(r-w).mean(),np.cos(r-w).mean())
        offy=np.arctan2(np.sin(y-w).mean(),np.cos(y-w).mean())
        print(f"  t=[{a:5.1f},{a+3.0:5.1f}) n={m.sum():4d} rate_w={wyv:5.2f} rate_ref={wr:5.2f} rate_yaw={yv:5.2f} off_ref={np.degrees(offr):+7.1f} off_yaw={np.degrees(offy):+7.1f} refspread={np.degrees(ru.max()-ru.min()):6.1f}")
