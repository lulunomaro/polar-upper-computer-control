import glob, os, math
import numpy as np
import pandas as pd
pd.set_option("display.width", 240)
files = sorted(glob.glob(r"build_artifacts/autoaim_live_*.csv"))
rows=[]
for f in files:
    try:
        d = pd.read_csv(f)
    except Exception as e:
        print("ERR", f, e); continue
    n=len(d)
    need = {"t","yaw","ref_yaw","err_ref_yaw","dx","dy","dz","ctrl","phase","mode","aim_mode","out_active","yaw_vel"}
    if not need.issubset(d.columns):
        print("MISSING", os.path.basename(f), set(need)-set(d.columns)); continue
    ctrl=pd.to_numeric(d["ctrl"],errors="coerce").to_numpy()
    valid = np.isfinite(ctrl) & (ctrl>0.5) & np.isfinite(d["dx"]) & np.isfinite(d["dy"])
    yaww = np.degrees(np.arctan2(d["dy"], d["dx"]))
    # unwrap world yaw
    t=d["t"].to_numpy()
    dt=np.diff(t); med_dt=np.median(dt[(dt>1e-4)&(dt<0.5)]) if np.any((dt>1e-4)&(dt<0.5)) else float('nan')
    # ref yaw movement
    ry = np.unwrap(pd.to_numeric(d["ref_yaw"],errors="coerce").to_numpy())
    ref_range = np.nanmax(ry)-np.nanmin(ry) if np.isfinite(ry).any() else float('nan')
    # ref rate
    rr = np.gradient(ry, t)
    act = pd.to_numeric(d["out_active"],errors="coerce").to_numpy()>0.5
    rows.append(dict(file=os.path.basename(f), n=n, dur=float(t[-1]-t[0]), med_dt=med_dt,
                     nvalid=int(valid.sum()),
                     phases="|".join(f"{k}:{v}" for k,v in d["phase"].value_counts().items()),
                     modes="|".join(f"{k}:{v}" for k,v in d["mode"].value_counts().items()),
                     aim_modes="|".join(f"{k}:{v}" for k,v in d["aim_mode"].value_counts().items()),
                     active_frac=float(act.mean()),
                     ref_range=ref_range, ref_p95rate=np.nanpercentile(np.abs(rr),95),
                     errX=float(pd.to_numeric(d["err_ref_yaw"],errors="coerce").abs().quantile(0.95))))
df=pd.DataFrame(rows)
print(df.to_string(index=False, float_format=lambda x: f"{x:.3f}"))
