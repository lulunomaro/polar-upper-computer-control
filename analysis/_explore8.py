import glob, os
import numpy as np, pandas as pd
def wrap(a): return np.arctan2(np.sin(a),np.cos(a))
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
        if len(sg)<800: continue
        tt=t[sg]; r=np.unwrap(ref[sg]); y=np.unwrap(yaw[sg])
        # detrend linear
        A=np.vstack([tt-tt.mean(),np.ones_like(tt)]).T
        r=r-A@np.linalg.lstsq(A,r,rcond=None)[0]; y=y-A@np.linalg.lstsq(A,y,rcond=None)[0]
        if r.std()<0.05: continue
        segs.append((name,tt[0],r,y,100.0))
print("segments:",len(segs))
# Welch: nfft 256 (2.56s) hann, 50% overlap
nfft=256; hop=128
fs=100.0
freqs=np.fft.rfftfreq(nfft,1/fs)
w=np.hanning(nfft)
Srr=np.zeros(len(freqs),complex); Syy=np.zeros_like(Srr); Syr=np.zeros_like(Srr); navg=0
for name,t0,r,y,fs_ in segs:
    n=len(r); k=0
    while k+nfft<=n:
        R=np.fft.rfft(r[k:k+nfft]*w); Y=np.fft.rfft(y[k:k+nfft]*w)
        Srr+=np.abs(R)**2; Syy+=np.abs(Y)**2; Syr+=Y*np.conj(R); navg+=1; k+=hop
Srr/=navg; Syy/=navg; Syr/=navg
H=Syr/Srr; coh=np.abs(Syr)**2/(Srr*Syy)
print("navg",navg)
df=pd.DataFrame(dict(f=freqs,mag=np.abs(H),phase=np.angle(H,deg=True),coh=coh))
df.to_csv("analysis/D_freqresp.csv",index=False)
for i,fq in enumerate(freqs):
    if fq<12.01:
        print(f"  f={fq:6.2f}Hz  |H|={np.abs(H[i]):6.3f}  ph={np.angle(H[i],deg=True):8.1f}deg  coh={coh[i]:5.2f}")
