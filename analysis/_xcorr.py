import numpy as np
segs=np.load("analysis/_segcache.npy",allow_pickle=True)
dt=0.001
print("segment +/- correlation lags: (k* = argmax corr, err@k*, err@0)")
allc=[]
for s in segs:
    r=s['r']-s['r'].mean(); y=s['y']-s['y'].mean()
    lag=np.arange(0,151)  # 0..150 ms
    c=np.array([np.dot(r[:len(r)-k] if k>0 else r, y[k:] if k>0 else y)/np.sqrt(np.dot(r[:len(r)-k] if k>0 else r,r[:len(r)-k] if k>0 else r)*np.dot(y[k:] if k>0 else y,y[k:] if k>0 else y)) for k in lag])
    k=np.argmax(c)
    e0=s['r']-s['y']; e_star=s['r'][:len(r)-k]-s['y'][k:] if k>0 else e0
    # rms on common
    rms=lambda x: np.sqrt(np.mean(x**2))
    print(f"  {s['name'][:34]:34s} t0={s['t0']:6.1f} rms@0={rms(e0)*1000:6.1f}mrad rms@lag={rms(e_star)*1000:6.1f}mrad lag*={k:3d}ms corr*={c[k]:.3f}")
    allc.append(c)
    if k>2:
        # linear fit lag: expected corell improves with lag; estimate via parabolic
        pass
C=np.mean(allc,axis=0)
print("\nmean corr vs lag (ms): ", " ".join(f"{i*10}:{C[i]:.3f}" for i in range(0,40,2)))
k=np.argmax(C); print("global argmax lag =",k*10,"ms")
# estimate by requiring 1/e point of correlation
th=1-1/np.e
print("lag to reach 1-1/e of peak:",np.argmax(C>th*C[k])*10,"ms")
