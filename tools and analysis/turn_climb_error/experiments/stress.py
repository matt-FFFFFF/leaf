# Tight spirals and pressure gusts: cases the learning gate is there to protect against
import numpy as np,json,sys
from pathlib import Path
import simulate_circling as C
W=Path('w_stress');W.mkdir(exist_ok=True);cases=[]
RATE=20;G=C.G
def flight(bank,sink):
    n=RATE*(60+120+60+180);t=np.arange(n)/RATE
    ramp=np.interp(t,[60,180,186,234,240,420],[0,0,1,1,0,0])
    phi=np.radians(bank)*ramp; v=10+8*ramp; w=-1-(sink-1)*ramp; w[t<60]=0; v[t<60]=0
    v=C.smooth(v,1);w=C.smooth(w,1)
    rate=np.where(v>1,G*np.tan(phi)/np.maximum(v,1),0);h=np.cumsum(rate)/RATE
    vel=np.c_[v*np.sin(h),v*np.cos(h),w];pos=np.cumsum(vel,0)/RATE+[0,0,1500];acc=np.gradient(vel,1/RATE,axis=0)
    return t,pos,vel,acc
for bank,sink in((0,1),(45,6),(60,12)):
  for gust in(0,5,15):
    for tau in(None,5):
      for seed in range(3):
        rng=np.random.default_rng(seed);t,p,v,a=flight(bank,sink);n=len(t)
        noise=C.bumps(n,rng)*np.clip((t-60)/10,0,1)[:,None]*[.15,.15,.08]*G
        s=C.integrate(noise[:,2]);s-=C.smooth(s,20);h=C.integrate(s);h-=C.smooth(h,20);noise[:,2]=np.gradient(np.gradient(h,1/RATE),1/RATE)
        climb=v[:,2]+np.gradient(h,1/RATE);alt=p[:,2]+h;f=(a+noise)/G+[0,0,1]
        vv=v.copy();vv[:1200]=v[1300];R=C.attitudes(f,vv);d=np.einsum('nji,nj->ni',R,f)
        m=d*(1+np.where(t<60,0,.01))[:,None]+rng.normal(0,.004,d.shape)
        g=rng.normal(size=n);x=np.zeros(n);k=1/RATE/2.
        for i in range(1,n):x[i]=x[i-1]*(1-k)+g[i]*np.sqrt(2*k)
        x*=gust*np.clip((t-60)/10,0,1)
        P=101325*(1-alt/44331)**(1/.190264)+rng.normal(0,1,n)+x
        up=C.estimated_up(R,m,tau);q=C.quaternion_for(up);name=f"s{bank}-{gust}-{tau}-{seed}"
        np.c_[m,q[:,1:],up,P].astype('<f4').tofile(W/f"{name}.in");np.save(W/f"{name}.npy",climb);cases.append((name,bank,gust,str(tau)))
json.dump(cases,open(W/'cases.json','w'))
