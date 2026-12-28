import numpy as np,json
for v in('cur','fix'):
    print(v,'tilt err climb: first valid s / peak error once valid / settles within 0.1 m/s at')
    for name,tilt,err,climb in json.load(open('w_start/cases.json')):
        o=np.fromfile(f'w_start/{name}.{v}','<f4').reshape(-1,4)[:,1];ok=np.isfinite(o);i=ok.argmax();e=abs(o-climb);bad=np.where(e[i:]>.1)[0]
        print(f'  {tilt:3}{err:+.2f} {climb}  {i/20:5.1f} {e[i:].max():6.2f} {(i+(bad[-1]+1 if len(bad) else 0))/20:6.1f}',end='\n' if climb else '   |')
    for s in('shake65','shake100'):
        o=np.fromfile(f'w_start/{s}.{v}','<f4').reshape(-1,4);e=o[:,1]-np.load('w_start/shake.npy');x=e[49*20:]
        print(' ',s,'after shaking: mean 1-5s %+.2f, 5-20s %+.2f, 20-60s %+.2f, bias %.3f g'%(e[49*20:53*20].mean(),e[53*20:68*20].mean(),e[68*20:108*20].mean(),o[53*20,2]))
