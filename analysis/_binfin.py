import glob,os,math
import numpy as np,pandas as pd
def wrap(a):return np.arctan2(np.sin(a),np.cos(a))
def am(a):return np.arctan2(np.sin(a).mean(),np.cos(a).mean())
files=sorted(glob.glob(r"build_artifacts/autoaim_live_*.csv"))
runs=[]
for f in files:
    n=os.path.basename(f);d=pd.read_csv(f)
    t=d["t"].to_numpy(float);yaw=d["yaw"].to_numpy(float);ref=d["ref_yaw"].to_numpy(float)
    dx=d["dx"].to_numpy(float);dy=d["dy"].to_numpy(float)
    ctrl=pd.to_numeric(d["ctrl"],errors="coerce").to_numpy(float)
    act=pd.to_numeric(d["out_active"],errors="coerce").to_numpy(float)>0.5
    trk=pd.to_numeric(d["aim_mode"],errors="coerce").to_numpy()==1
    m=np.isfinite(ctrl)&(ctrl>0.5)&np.isfinite(dx)&np.isfinite(dy)&act&trk
    idx=np.where(m)[0]
    if len(idx)<150: continue
    tt=t[idx];w=np.unwrap(np.arctan2(dy[idx],dx[idx]));r=np.unwrap(ref[idx]);y=np.unwrap(yaw[idx])
    off=am(w-y);eP=wrap(w-y-off)
    eG=wrap(ref[idx]-yaw[idx]);eG=wrap(eG-am(eG))
    rref=r+am(w-r);eS=wrap(w-rref);eS=wrap(eS-am(eS))
    h=5;X=np.vstack([np.arange(-h,h+1)**k for k in range(3)]).T;P=np.linalg.pinv(X);ws=w.copy()
    for i in range(h,len(w)-h): ws[i]=P[0]@w[i-h:i+h+1]
    eJ=wrap(w-ws)
    rr=np.gradient(r,tt)
    for lo,hi in [(0.2,0.6),(0.6,1.0),(1.0,1.5),(1.5,2.5),(2.5,4.0),(4.0,7.0)]:
        mm=(np.abs(rr)>=lo)&(np.abs(rr)<hi)
        if mm.sum()<60: continue
        runs.append(dict(file=n,lo=lo,hi=hi,n=int(mm.sum()),rate=float(np.median(np.abs(rr[mm]))),
            ep=float(np.median(np.abs(eP[mm]))*1000),ep90=float(np.percentile(np.abs(eP[mm]),90)*1000),
            eg=float(np.median(np.abs(eG[mm]))*1000),es=float(np.median(np.abs(eS[mm]))*1000),ej=float(np.median(np.abs(eJ[mm]))*1000)))
D=pd.DataFrame(runs)
# pool across runs weighted by n
print("Combined per-rate-bin medians (weighted across runs):")
for lo,hi in [(0.2,0.6),(0.6,1.0),(1.0,1.5),(1.5,2.5),(2.5,4.0),(4.0,7.0)]:
    g=D[(D.lo==lo)&(D.hi==hi)]
    if len(g)==0: continue
    wts=g.n/g.n.sum()
    print(f"  ref rate[{lo:.1f},{hi:.1f}) runs={len(g):2d} n={int(g.n.sum()):6d} med|rate|={np.average(g.rate,weights=wts):5.2f} "
          f"point med={np.average(g.ep,weights=wts):6.1f}mrad p90={np.average(g.ep90,weights=wts):6.1f} "
          f"| gimbal={np.average(g.eg,weights=wts):6.1f} slew={np.average(g.es,weights=wts):5.1f} jitter={np.average(g.ej,weights=wts):5.1f}")
