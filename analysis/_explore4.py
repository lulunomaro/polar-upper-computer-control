import glob, os, math
import numpy as np, pandas as pd
np.set_printoptions(precision=3,suppress=True)
def wrap(a): return np.arctan2(np.sin(a),np.cos(a))
def uw(seq):
    return np.unwrap(seq)
files=sorted(glob.glob(r"build_artifacts/autoaim_live_*.csv"))
for f in files:
    d=pd.read_csv(f)
    t=d["t"].to_numpy(); ref=d["ref_yaw"].to_numpy(); yaw=d["yaw"].to_numpy()
    ctrl=pd.to_numeric(d["ctrl"],errors="coerce").to_numpy()
    dx=d["dx"].to_numpy(); dy=d["dy"].to_numpy()
    valid=np.isfinite(ctrl)&(ctrl>0.5)&np.isfinite(dx)&np.isfinite(dy)
    act=pd.to_numeric(d["out_active"],errors="coerce").to_numpy()>0.5
    m=valid&act
    if m.sum()<200: 
        print("SKIP",os.path.basename(f),"valid&active",int(m.sum())); continue
    idx=np.where(m)[0]
    tt=t[idx]; w=np.unwrap(np.arctan2(dy[idx],dx[idx])); r=np.unwrap(ref[idx]); y=np.unwrap(yaw[idx])
    # align
    offr=np.arctan2(np.sin(ref[idx]-np.arctan2(dy[idx],dx[idx])).mean(),np.cos(ref[idx]-np.arctan2(dy[idx],dx[idx])).mean())
    r=np.unwrap(ref[idx]-offr)
    # e_true = cmd - yaw in unwrapped terms
    # cmd = state.yaw + wrap(world - att) -> use unwrapped w and offset: e_point = (y + wrap(w-offy?)) ... but offset unknown
    # use: cmd_ref - y = wrap(ref - yaw) already err_ref_yaw; target-ref = cmd - ref
    # recompute cmd unwrapped: c = y + (w - att) where att chosen so that (y - att) mean aligned to w-off ? 
    # Instead: define c via round-to-nearest relation: c_k = r_k + wrap(cmd_k - ref_k); cmd_k = yaw_k + wrap(w_k - att_k) where att_k ~ yaw_k - w_k + const.
    # att = state.yaw + off (off = state.yaw - att.yaw, unknown const). att = y - offa -> cmd = y + wrap(w - y + offa) = w+offa (mod)
    # so cmd tracks w+offa -> pointing error = cmd - y. Estimate offa from matching cmd to ref: 
    # ref ~ cmd = y + wrap(w - y + offa)  ->  solve offa by least squares: offa = angle(mean(exp(i*(ref - y - w + y))))= angle(mean(exp(i*(ref-w))))
    offa=np.arctan2(np.sin(ref[idx]-np.arctan2(dy[idx],dx[idx])).mean(),np.cos(ref[idx]-np.arctan2(dy[idx],dx[idx])).mean())
    cmd = y + wrap(w - y + offa)
    etrue = cmd - y
    etarg = cmd - r
    eyaw = r - y
    g=np.gradient(r,tt)
    print(f"== {os.path.basename(f)} active&valid={m.sum()}")
    for name,e in (("e_true",etrue),("e_targ",etarg),("e_ref-yaw",eyaw)):
        a=np.abs(e)
        print(f"   |{name:9s}| rms={np.sqrt((e**2).mean()):.3f} med={np.median(a):.3f} p90={np.percentile(a,90):.3f} p99={np.percentile(a,99):.3f} max={a.max():.3f}")
    print(f"   ref rate: med|.|={np.median(np.abs(g)):.2f} p90={np.percentile(np.abs(g),90):.2f}  frac|g|>1={np.mean(np.abs(g)>1):.2f}")
