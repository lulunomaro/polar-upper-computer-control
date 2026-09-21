import glob, os, math
import numpy as np, pandas as pd
pd.set_option("display.width",260); pd.set_option("display.max_columns",60)

def wrap(a): return np.arctan2(np.sin(a),np.cos(a))

files=sorted(glob.glob(r"build_artifacts/autoaim_live_*.csv"))
for f in files:
    d=pd.read_csv(f)
    t=d["t"].to_numpy(); yaw=d["yaw"].to_numpy(); ref=d["ref_yaw"].to_numpy()
    ctrl=pd.to_numeric(d["ctrl"],errors="coerce").to_numpy()
    dx=d["dx"].to_numpy(); dy=d["dy"].to_numpy()
    valid=np.isfinite(ctrl)&(ctrl>0.5)&np.isfinite(dx)&np.isfinite(dy)
    if valid.sum()<10: 
        print(os.path.basename(f),"no valid"); continue
    # world yaw (unwrapped over valid frames)
    wy=np.arctan2(dy,dx)
    # unwrap using time-ordered valid indices
    idx=np.where(valid)[0]
    w=np.unwrap(wy[idx])
    # ref at same indices
    r=ref[idx]
    # align ref to w: compute mean wrapped difference
    diff=wrap(r-w)
    off=np.arctan2(np.sin(diff).mean(),np.cos(diff).mean())
    rmod=wrap(r-off)
    wmod=wrap(w)
    e=wrap(wmod-rmod)  # target-minus-ref proxy (bridged)
    absE=np.abs(e)
    # rate of world yaw
    rr=np.gradient(w, t[idx])
    # yaw tracking err vs ref
    ey=wrap(ref-yaw)
    print(f"== {os.path.basename(f)}  valid={valid.sum()}")
    print(f"   ref range(no-unwrap)={np.nanmax(ref)-np.nanmin(ref):+.3f}  yaw range={yaw.max()-yaw.min():.3f}")
    print(f"   world-yaw range={w.max()-w.min():.3f}  ref-vs-world ~ consistent? corr={np.corrcoef(r,w)[0,1]:+.3f}")
    print(f"   |target-ref| med={np.median(absE):.3f} p90={np.percentile(absE,90):.3f} p99={np.percentile(absE,99):.3f} max={absE.max():.3f}")
    print(f"   |yaw-ref|    med={np.median(np.abs(ey)):.3f} p90={np.percentile(np.abs(ey),90):.3f} p99={np.percentile(np.abs(ey),99):.3f}")
    print(f"   |world rate| med={np.median(np.abs(rr)):.2f} p90={np.percentile(np.abs(rr),90):.2f}  |ref-yaw slope| med={np.median(np.abs(np.gradient(ref,t))):.2f}")
