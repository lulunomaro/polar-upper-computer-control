import numpy as np
np.random.seed(0)
DT=0.001; T=3.0
# Effective identified yaw-loop (ref->yaw): first-order + 85ms delay (fit on real data, coh>0.4)
TAU=0.030; TD=0.085
# plant (velocity cmd -> yaw velocity): first order, identified to reproduce the loop bandwidth
# dc gain gv = dyaw/dt / vcmd ; from data error*Kp ~ commanded rate
# choose plant so closed loop bandwidth matches the fit at low freq.
# model: vdot = (gv*vcmd - v)/Tv ; with Tv=0.030 -> gv=1.0
GV=1.0; TV=0.030
# inner velocity loop: tau = Kvp*(vcmd - v), clamped to +/- tau_max, plus stiction feedforward
KP_V=1.482; STICT=0.35
def sim(ref_rate, kp=15.0, tau_max=1.0, vcap=3.0, ff=0.0, shat=True):
    n=int(T/DT); r=np.zeros(n); y=np.zeros(n); v=np.zeros(n); e=np.zeros(n)
    for k in range(1,n):
        r[k]=r[k-1]+ref_rate*DT
        e[k]=r[k]-y[k]
        vcmd=np.clip(kp*e[k]+ff*ref_rate,-vcap,vcap)
        tau=KP_V*(vcmd-v[k-1])
        if shat:
            if abs(tau)>tau_max: tau=np.sign(tau)*tau_max
            elif abs(v[k-1])<0.02 and abs(vcmd)<0.05: tau=0.0
        tau=tau-np.sign(vcmd)*STICT if abs(vcmd)>0.02 and shat else tau
        v[k]=v[k-1]+DT*(GV*tau-v[k-1])/TV if False else v[k-1]+DT*(tau-0.25*v[k-1])/0.0325
        if np.sign(v[k])!=np.sign(v[k-1]) and abs(v[k])<0.003: v[k]=0.0
        y[k]=y[k-1]+v[k]*DT
    # steady-state window 1.0-3.0s
    a=int(1.0/DT); return y,r,e,a
for rate in (0.5,1.0,2.0,3.0):
    base=sim(rate,kp=15,tau_max=1.0,vcap=3.0)
    A=sim(rate,kp=20,tau_max=1.0,vcap=3.0)
    B=sim(rate,kp=15,tau_max=1.5,vcap=3.0)
    C=sim(rate,kp=15,tau_max=1.0,vcap=4.0)
    rows=[]
    for nm,s in (("base",base),("kp20",A),("tau1.5",B),("cap4",C)):
        e=s[2][s[3]:]; rows.append((nm,np.median(np.abs(e)),np.abs(e).max(),np.mean(np.abs(s[1][s[3]:]-s[0][s[3]:]))))
    print(f"ref_rate={rate} rad/s  base med|e|={rows[0][1]:.4f}  "+ " | ".join(f"{n}:med={m:.4f}({100*(1-m/rows[0][1]):+.0f}%) maxstep={mx:.3f}" for n,m,mx,_ in rows[1:]))
