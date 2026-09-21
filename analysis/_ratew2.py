import glob,os
import numpy as np, pandas as pd
files=sorted(glob.glob(r"build_artifacts/autoaim_live_*.csv"))
rows=[]
for f in files:
    name=os.path.basename(f); d=pd.read_csv(f)
    t=d["t"].to_numpy(float); yy=d["yaw"].to_numpy(float); ref=d["ref_yaw"].to_numpy(float)
    ctrl=pd.to_numeric(d["ctrl"],errors="coerce").to_numpy(float)
    act=pd.to_numeric(d["out_active"],errors="coerce").to_numpy(float)>0.5
    trk=pd.to_numeric(d["aim_mode"],errors="coerce").to_numpy()==1
    m=np.isfinite(ctrl)&(ctrl>0.5)&act&trk
    idx=np.where(m)[0]
    for sg in np.split(idx,np.where(np.diff(idx)>1)[0]+1):
        if len(sg)<500: continue
        tt=t[sg];r=np.unwrap(ref[sg]);y=np.unwrap(yy[sg])
        e=r-y;rr=np.gradient(r,tt);vy=np.gradient(y,tt)
        W=100
        for s in range(0,len(tt)-W,25):
            rw=rr[s:s+W];ew=e[s:s+W];vw=vy[s:s+W]
            if np.std(rw)>0.45: continue
            mr=np.mean(rw)
            if abs(mr)<0.10: continue
            rows.append(dict(file=name,t0=float(tt[s]+W/200),rate_ref=float(mr),err=float(np.mean(ew)),
                             vcmd=float(np.mean(15*ew)),vyaw=float(np.mean(vw)),tau=float(np.mean(1.482*15*ew-vw))))
Wn=pd.DataFrame(rows); print("windows:",len(Wn))
Wn.to_csv("analysis/D_ratewindows.csv",index=False)
if len(Wn):
  for lo,hi in [(0.1,0.5),(0.5,1.0),(1.0,1.5),(1.5,2.5),(2.5,20)]:
    g=Wn[(Wn.rate_ref.abs()>=lo)&(Wn.rate_ref.abs()<hi)]
    print(f"rate[{lo:4.2f},{hi:4.2f}) n={len(g):3d} " + ("" if len(g)==0 else f"med|e|={g.err.abs().median()*1000:6.1f}mrad med|tau_need|={g.tau.abs().median():5.2f}N.m med|vcmd|={g.vcmd.abs().median():5.2f} med|vyaw|={g.vyaw.abs().median():5.2f}"))
  s=Wn[Wn.rate_ref.abs()<=2.0]; A=s.rate_ref.to_numpy();b=s.err.to_numpy()
  print(f"through-origin |rate|<=2: e={A@b/(A@A):.4f}*rate_ref (n={len(s)})")
  s2=Wn[Wn.rate_ref.abs()<=1.2]; A2=s2.rate_ref.to_numpy();b2=s2.err.to_numpy()
  print(f"through-origin |rate|<=1.2: e={A2@b2/(A2@A2):.4f}*rate_ref (n={len(s2)})")
