import numpy as np, pickle
segs=np.load("analysis/_segcache.npy",allow_pickle=True)
fs=100.0;nfft=256;hop=128;wnd=np.hanning(nfft)
freqs=np.fft.rfftfreq(nfft,1/fs)
Srr=np.zeros_like(freqs);Syy=np.zeros_like(freqs);Syr=np.zeros_like(freqs,dtype=complex);na=0
for s in segs:
    k=0
    while k+nfft<=len(s['r']):
        R=np.fft.rfft(s['r'][k:k+nfft]*wnd);Y=np.fft.rfft(s['y'][k:k+nfft]*wnd)
        Srr+=abs(R)**2;Syy+=abs(Y)**2;Syr+=Y*np.conj(R);na+=1;k+=hop
Srr/=na;Syy/=na;Syr/=na;H=Syr/Srr;coh=np.abs(Syr)**2/(Srr*Syy)
def fit(sel,label):
    best=None
    for K in np.arange(0.80,1.16,0.01):
        for tau in np.arange(0.01,0.35,0.002):
            for Td in np.arange(0.0,0.14,0.002):
                Hm=K*np.exp(-1j*2*np.pi*freqs*Td)/(1+1j*2*np.pi*freqs*tau)
                c=np.sum(np.abs(H[sel]-Hm[sel])**2)
                if best is None or c<best[0]: best=(c,K,tau,Td)
    c,K,tau,Td=best
    print(f"{label}: K={K:.2f} tau={tau*1000:.0f}ms f_bw={1/(2*np.pi*tau):.2f}Hz Td={Td*1000:.0f}ms sse={c:.4f}")
    # phase-only delay estimate
    ph=np.unwrap(np.angle(H[sel]))
    return K,tau,Td
sel=(freqs>0.2)&(freqs<2.0)&(coh>0.5); fit(sel,"band0.2-2.0Hz,coh>0.5")
sel=(freqs>0.2)&(freqs<3.2)&(coh>0.4); fit(sel,"band0.2-3.2Hz,coh>0.4")
sel=(freqs>0.2)&(freqs<1.3)&(coh>0.7); fit(sel,"band0.2-1.3Hz,coh>0.7")
# also pure phase lag in 0.4-1.3
sel=(freqs>0.35)&(freqs<1.35)&(coh>0.7)
ph=np.angle(H[sel]); f=freqs[sel]
A=np.vstack([-2*np.pi*f,np.ones_like(f)]).T
sol,*_=np.linalg.lstsq(A,ph,rcond=None)
print(f"phase fit 0.35-1.35Hz: equivalent delay={sol[0]*1000:.0f}ms intercept={np.degrees(sol[1]):.1f}deg")
