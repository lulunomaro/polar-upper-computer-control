import glob, os
import numpy as np, pandas as pd
def wrap(a): return np.arctan2(np.sin(a),np.cos(a))
files=sorted(glob.glob(r"build_artifacts/autoaim_live_*.csv"))
segs=[]
for f in files:
    name=os.path.basename(f); d=pd.read_csv(f)
    t=d["t"].to_numpy(float); yy=d["yaw"].to_numpy(float); ref=d["ref_yaw"].to_numpy(float)
    dx=d["dx"].to_numpy(float); dy=d["dy"].to_numpy(float)
    ctrl=pd.to_numeric(d["ctrl"],errors="coerce").to_numpy(float)
    act=pd.to_numeric(d["out_active"],errors="coerce").to_numpy(float)>0.5
    trk=pd.to_numeric(d["aim_mode"],errors="coerce").to_numpy()==1
    m=np.isfinite(ctrl)&(ctrl>0.5)&act&trk&np.isfinite(dx)&np.isfinite(dy)
    idx=np.where(m)[0]
    for sg in np.split(idx,np.where(np.diff(idx)>1)[0]+1):
        if len(sg)<600: continue
        tt=t[sg]; r=np.unwrap(ref[sg]); y=np.unwrap(yy[sg]); w=np.unwrap(np.arctan2(dy[sg],dx[sg]))
        A=np.vstack([tt-tt.mean(),np.ones_like(tt)]).T
        rr=r-A@np.linalg.lstsq(A,r,rcond=None)[0]; yA=y-A@np.linalg.lstsq(A,y,rcond=None)[0]; ww=w-A@np.linalg.lstsq(A,w,rcond=None)[0]
        if rr.std()<0.03: continue
        segs.append(dict(name=name,t0=tt[0],t=tt-tt[0],r=rr,y=yA,w=ww))
print("segments used:",len(segs), "total samples",sum(len(s['t']) for s in segs))
np.save("analysis/_segcache.npy",np.array(segs,dtype=object),allow_pickle=True)
# ---- frequency response (Welch, nfft=256) for ref->yaw ----
nfft=256;hop=128;fs=100.0;wnd=np.hanning(nfft)
freqs=np.fft.rfftfreq(nfft,1/fs)
Srr=np.zeros_like(freqs);Syy=np.zeros_like(freqs);Syr=np.zeros_like(freqs,dtype=complex);navg=0
for s in segs:
    k=0
    while k+nfft<=len(s['r']):
        R=np.fft.rfft(s['r'][k:k+nfft]*wnd);Y=np.fft.rfft(s['y'][k:k+nfft]*wnd)
        Srr+=np.abs(R)**2;Syy+=np.abs(Y)**2;Syr+=Y*np.conj(R);navg+=1;k+=hop
Srr/=navg;Syy/=navg;Syr/=navg; H=Syr/Srr; coh=np.abs(Syr)**2/(Srr*Syy)
# fit first-order + delay: H(f)=K exp(-j2pi f Td)/(1+j2pi f tau)
def cost(p):
    K,tau,Td=p
    Hm=K*np.exp(-1j*2*np.pi*freqs*Td)/(1+1j*2*np.pi*freqs*tau)
    sel=(freqs>0.2)&(freqs<3.2)&(coh>0.4)
    return np.sum((np.abs(H[sel]-Hm[sel]))**2)
from itertools import product
best=None
for K in np.arange(0.8,1.15,0.02):
  for tau in np.arange(0.02,0.30,0.005):
    for Td in np.arange(0.0,0.10,0.005):
      c=cost((K,tau,Td))
      if best is None or c<best[0]: best=(c,K,tau,Td)
print("best fit K,tau,Td,sse:",best)
c,Kb,taub,Tdb=best
fb=1.0/(2*np.pi*taub)
print(f"bandwidth(first-order -3dB)={fb:.2f} Hz ; time const={taub*1000:.0f} ms ; pure delay={Tdb*1000:.0f} ms ; DC gain={Kb:.2f}")
sel=(freqs>0.2)&(freqs<3.2)&(coh>0.4)
Hm=Kb*np.exp(-1j*2*np.pi*freqs*Tdb)/(1+1j*2*np.pi*freqs*taub)
print("nmse mag:",np.mean((np.abs(H[sel])-np.abs(Hm[sel]))**2)/np.mean(np.abs(H[sel])**2))
# ---- pointing error decomposition in the world frame ----
rows=[]
for s in segs:
    e_point=wrap(s['w']-s['y'])
    off=wrap(np.arctan2(np.sin(e_point).mean(),np.cos(e_point).mean()))
    e_point=wrap(e_point-off)
    # target world -> reference: reference is derived from target through the slew limiter; approximate target angle
    # align w to r and take residual (target error not explained by constant): measures slew lag
    e_slew=wrap(s['w']-s['r']); e_slew=wrap(e_slew-np.arctan2(np.sin(e_slew).mean(),np.cos(e_slew).mean()))
    # component decomposition: pointing = slew + gimbal
    e_gimbal=wrap(s['r']-s['y']); e_gimbal=wrap(e_gimbal-np.arctan2(np.sin(e_gimbal).mean(),np.cos(e_gimbal).mean()))
    rows.append(dict(name=s['name'],t0=s['t0'],n=len(s['t']),
        point_med=np.median(np.abs(e_point)),point_p90=np.percentile(np.abs(e_point),90),point_rms=np.sqrt((e_point**2).mean()),
        slew_med=np.median(np.abs(e_slew)),slew_p90=np.percentile(np.abs(e_slew),90),slew_rms=np.sqrt((e_slew**2).mean()),
        gim_med=np.median(np.abs(e_gimbal)),gim_p90=np.percentile(np.abs(e_gimbal),90),gim_rms=np.sqrt((e_gimbal**2).mean())))
D=pd.DataFrame(rows); D.to_csv("analysis/D_decomp.csv",index=False)
print(D.to_string(index=False,float_format=lambda x:f"{x:.4f}"))
R=D[['point_rms','slew_rms','gim_rms']].mean()
print("mean of segment metrics (rad): point=%.3f slew=%.3f gimbal=%.3f"%(R.point_rms,R.slew_rms,R.gim_rms))
print("share var: slew=%.1f%% gimbal=%.1f%%"%(100*R.slew_rms**2/(R.slew_rms**2+R.gim_rms**2),100*R.gim_rms**2/(R.slew_rms**2+R.gim_rms**2)))
