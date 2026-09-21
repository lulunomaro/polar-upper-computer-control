import glob, os
import numpy as np, pandas as pd
files=sorted(glob.glob(r"build_artifacts/autoaim_live_*.csv"))
segs=[]
for f in files:
    name=os.path.basename(f); d=pd.read_csv(f)
    t=d["t"].to_numpy(float); yaw=d["yaw"].to_numpy(float); ref=d["ref_yaw"].to_numpy(float)
    ctrl=pd.to_numeric(d["ctrl"],errors="coerce").to_numpy(float)
    act=pd.to_numeric(d["out_active"],errors="coerce").to_numpy(float)>0.5
    trk=pd.to_numeric(d["aim_mode"],errors="coerce").to_numpy()==1
    m=np.isfinite(ctrl)&(ctrl>0.5)&act&trk
    idx=np.where(m)[0]
    for sg in np.split(idx,np.where(np.diff(idx)>1)[0]+1):
        if len(sg)<400: continue
        tt=t[sg]; r=np.unwrap(ref[sg]); y=np.unwrap(yaw[sg])
        A=np.vstack([tt-tt.mean(),np.ones_like(tt)]).T
        r=r-A@np.linalg.lstsq(A,r,rcond=None)[0]; y=y-A@np.linalg.lstsq(A,y,rcond=None)[0]
        if r.std()<0.03: continue
        print(f"seg {name} t0={tt[0]:7.2f} n={len(sg):5d} rstd={r.std():.3f} ystd={y.std():.3f}")
        segs.append((name,tt[0],r,y))
res={}
for nfft,hop in ((128,64),(256,128)):
    freqs=np.fft.rfftfreq(nfft,1/100.0); w=np.hanning(nfft)
    Srr=np.zeros(len(freqs)); Syy=np.zeros_like(Srr); Syr=np.zeros(len(freqs),complex); navg=0
    for name,t0,r,y in segs:
        k=0
        while k+nfft<=len(r):
            R=np.fft.rfft(r[k:k+nfft]*w); Y=np.fft.rfft(y[k:k+nfft]*w)
            Srr+=np.abs(R)**2; Syy+=np.abs(Y)**2; Syr+=Y*np.conj(R); navg+=1; k+=hop
    Srr/=navg;Syy/=navg;Syr/=navg
    H=Syr/Srr; coh=np.abs(Syr)**2/(Srr*Syy)
    res[nfft]=(freqs,H,coh)
    print(f"--- nfft={nfft} navg={navg} ---")
    for i,fq in enumerate(freqs):
        if 0.2<=fq<=6.0:
            print(f"  f={fq:5.2f}Hz |H|={abs(H[i]):6.3f} ph={np.angle(H[i],deg=True):7.1f} coh={coh[i]:5.2f}")
    np.save(f"analysis/_fr_{nfft}.npy",np.vstack([freqs,np.abs(H),np.angle(H,deg=True),coh]))
