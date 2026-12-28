# Starting up: orientation still converging, up to 5 % sensor error, at rest or already climbing. Also shaking.
import numpy as np,json
from pathlib import Path
import simulate_circling as C
W=Path('w_start');W.mkdir(exist_ok=True);cases=[];n=20*120;t=np.arange(n)/20
for tilt in(0,20,40):
  for err in(-.05,0,.05):
    for climb in(0,3):
      rng=np.random.default_rng(1);th=np.radians(tilt)*np.exp(-t/3)
      m=np.tile([0,0,1.],(n,1))*(1+err)+rng.normal(0,.004,(n,3))
      up=np.c_[np.sin(th),0*t,np.cos(th)];q=C.quaternion_for(up)
      P=101325*(1-(100+climb*t)/44331)**(1/.190264)+rng.normal(0,1,n)
      name=f'st{tilt}-{err}-{climb}';np.c_[m,q[:,1:],up,P].astype('<f4').tofile(W/f'{name}.in');cases.append((name,tilt,err,climb))
json.dump(cases,open(W/'cases.json','w'))
# Shaking by hand for 8 s at 40 s, 1 Hz 3 g, with only 65 % of it measured (from imu_bias_maneuver.py)
a=np.where((t>=40)&(t<48),3*C.G*np.sin(2*np.pi*t),0);v=np.cumsum(a)/20;p=100+np.cumsum(v)/20
for name,k in(('shake65',.65),('shake100',1.)):
    m=np.c_[0*t,0*t,.99+k*a/C.G];up=np.tile([0,0,1.],(n,1))
    np.c_[m,0*up,up,101325*(1-p/44331)**(1/.190264)].astype('<f4').tofile(W/f'{name}.in')
np.save(W/'shake.npy',v)
