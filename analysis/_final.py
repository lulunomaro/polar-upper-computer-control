import glob,os
import numpy as np, pandas as pd
def wrap(a): return np.arctan2(np.sin(a),np.cos(a))
def am(a): return np.arctan2(np.sin(a).mean(),np.cos(a).mean())
files=sorted(glob.glob(r"build_artifacts/autoaim_live_*.csv"))
rows=[];agg=[]
for f in files:
    name=os.path.basename(f);d=pd.read_csv(f)
    t=d["t"].to_numpy(float);yaw=d["yaw"].to_numpy(float);ref=d["ref_yaw"].to_numpy(float)
    ey=d["err_ref_yaw"].to_numpy(float);yv=d["yaw_vel"].to_numpy(float)
    dx=d["dx"].to_numpy(float);dy=d["dy"].to_numpy(float)
    ctrl=pd.to_numeric(d["ctrl"],errors="coerce").to_numpy(float)
    act=pd.to_numeric(d["out_active"],errors="coerce").to_numpy(float)>0.5
    trk=pd.to_numeric(d["aim_mode"],errors="coerce").to_numpy()==1
    valid=np.isfinite(ctrl)&(ctrl>0.5)&np.isfinite(dx)&np.isfinite(dy)
    m=valid&act&trk
    if m.sum()<150: continue
    idx=np.where(m)[0]
    w=wrap(np.arctan2(dy[idx],dx[idx]));r=np.unwrap(ref[idx]);y=np.unwrap(yaw[idx])
    # pointing error in the world frame: target minus actual pointing proxy(state yaw), offset removed
    eP=wrap(w-np.unwrap(yaw[idx]));eP=wrap(eP-am(eP))
    # gimbal tracking error r-y offset removed
    eG=wrap(ref[idx]-yaw[idx]);eG=wrap(eG-am(eG))
    # target -> reference residual (slew-lag), offset removed
    eS=wrap(np.unwrap(np.arctan2(dy[idx],dx[idx]))-(r+am(np.unwrap(np.arctan2(dy[idx],dx[idx]))-r)));eS=wrap(eS-am(eS))
    # aim-direction jitter: 2nd-order Savitzky-Golay residual on the unwrapped world angle
    wn=np.unwrap(w); win=11;h=win//2
    X=np.vstack([np.arange(-h,h+1)**k for k in range(3)]).T;P=np.linalg.pinv(X);ws=wn.copy()
    for i in range(h,len(wn)-h): ws[i]=P[0]@wn[i-h:i+h+1]
    eJ=wrap(wn-ws)
    P90=lambda v:np.percentile(np.abs(v),90)
    rows.append(dict(file=name,n=int(m.sum()),
        point_med=np.median(np.abs(eP))*1000,point_p90=P90(eP)*1000,point_rms=np.sqrt((eP**2).mean())*1000,
        gim_med=np.median(np.abs(eG))*1000,gim_p90=P90(eG)*1000,gim_rms=np.sqrt((eG**2).mean())*1000,
        slew_med=np.median(np.abs(eS))*1000,slew_p90=P90(eS)*1000,slew_rms=np.sqrt((eS**2).mean())*1000,
        jit_med=np.median(np.abs(eJ))*1000,jit_p90=P90(eJ)*1000,jit_rms=np.sqrt((eJ**2).mean())*1000,
        ref_p95=np.percentile(np.abs(np.gradient(np.unwrap(ref[idx]),t[idx])),95),
        yaw_p95=np.percentile(np.abs(np.gradient(np.unwrap(yaw[idx]),t[idx])),95)))
D=pd.DataFrame(rows)
D.to_csv("analysis/D_final_decomp.csv",index=False)
print("Per-run metrics (mrad), active tracking samples only")
print(D.to_string(index=False,float_format=lambda v:f"{v:8.1f}"))
# pooled
tot=D[['point_rms','gim_rms','slew_rms','jit_rms']].mean()
print("\nPooled mean of per-run RMS (rad):",{k:round(float(v)/1000,4) for k,v in tot.items()})
g,s,j=tot.gim_rms,tot.slew_rms,tot.jit_rms
print(f"variance shares: gimbal={100*g*g/(g*g+s*s+j*j):.1f}% slew={100*s*s/(g*g+s*s+j*j):.1f}% jitter={100*j*j/(g*g+s*s+j*j):.1f}%")
# combined measured tracking error vs reference rate: pooled from all active samples, binned by ref rate
allr=[];alle=[];allyv=[]
for f in files:
    d=pd.read_csv(f)
    ctrl=pd.to_numeric(d["ctrl"],errors="coerce").to_numpy(float)
    act=pd.to_numeric(d["out_active"],errors="coerce").to_numpy(float)>0.5
    trk=pd.to_numeric(d["aim_mode"],errors="coerce").to_numpy()==1
    m=np.isfinite(ctrl)&(ctrl>0.5)&act&trk
    idx=np.where(m)[0]
    if len(idx)<150: continue
    dt=np.gradient(d["t"].to_numpy(float)[idx]); rr=np.gradient(np.unwrap(d["ref_yaw"].to_numpy(float)[idx]),d["t"].to_numpy(float)[idx])
    e=wrap(d["err_ref_yaw"].to_numpy(float)[idx]-am(d["err_ref_yaw"].to_numpy(float)[idx]))
    allr.append(rr);alle.append(e);allyv.append(d["yaw_vel"].to_numpy(float)[idx])
R=np.concatenate(allr);E=np.concatenate(alle);Y=np.concatenate(allyv)
print("\nBinned tracking error vs reference angular rate (pooled, all runs):")
bins=[(0.2,0.6),(0.6,1.0),(1.0,1.5),(1.5,2.5),(2.5,4.0),(4.0,7.0)]
for lo,hi in bins:
    m=(np.abs(R)>=lo)&(np.abs(R)<hi)
    if m.sum()<50: continue
    print(f"  |w_ref| in [{lo:.1f},{hi:.1f}) n={m.sum():6d} med|w_ref|={np.median(np.abs(R[m])):5.2f} med|e|={np.median(np.abs(E[m]))*1000:6.1f} mrad p90={np.percentile(np.abs(E[m]),90)*1000:6.1f} med|yaw_v|={np.median(np.abs(Y[m])):5.2f}")
# error per unit rate in the linear band
m=np.abs(R)<1.5
gfit=(R[m]@E[m])/(R[m]@R[m]); print(f"\nglobal through-origin fit |w_ref|<1.5: e={gfit:.4f}*w_ref  (rms resid {np.sqrt(np.mean((E[m]-gfit*R[m])**2))*1000:.1f} mrad)")
