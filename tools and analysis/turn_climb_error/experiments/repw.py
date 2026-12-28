import json,numpy as np
k=np.ones(20)/20; load=lambda p:np.fromfile(p,'<f4').reshape(-1,4)
def stats(v):
    C=[];M=[];Sd=[]
    for w in('work','w_shift'):
        for c in json.load(open(w+'/cases.json')):
            t=np.load(f"{w}/{c['name']}.npz");tr=np.convolve(t['climb'],k)[:len(t['climb'])];o=load(f"{w}/{c['name']}.{v}");e=o[:,0]-tr[:len(o)]
            m=np.arange(len(e))>=2400;m&=np.isfinite(e);q=e[m];M.append(abs(q[:len(q)//1200*1200].reshape(-1,1200).mean(1)).max())
            for kind in('circling','straight'):C.append(abs(e[m&t[kind][:len(o)]].mean()))
            Sd.append(e[m].std())
    out=f'{v}: thermal max|mean| {max(C):.3f} worst 1min {max(M):.3f} spread {np.mean(Sd):.3f}'
    D={}
    for name,b,g,tau in json.load(open('w_stress/cases.json')):
        c=np.load(f'w_stress/{name}.npy');tr=np.convolve(c,k)[:len(c)];e=load(f'w_stress/{name}.{v}')[:,0]-tr;s=lambda a,z:e[a*20:z*20].mean()
        D.setdefault((b,g),[]).append([s(120,180),s(190,234),s(242,262),s(262,420)])
    out+='\n   stress max|run mean| before/spiral/after/later '+' '.join('%.2f'%x for x in np.max([abs(np.mean(d[3:] if len(d)>3 else d,0)) for d in D.values()],0))
    P=[];Q=[];R=[]
    for name,tilt,err,climb in json.load(open('w_start/cases.json')):
        o=load(f'w_start/{name}.{v}');x=o[:,1];ok=np.isfinite(x);i=ok.argmax();e=x-climb
        P.append(abs(e[i:]).max());Q.append(abs(e[120:200].mean()));R.append(abs(e[200:400].mean()))
        if tilt==40 and climb==0: out+=f'\n   tilt40 err{err:+.2f}: valid {i/20:.1f}s peak {P[-1]:.2f}, mean 6-10s {e[120:200].mean():+.3f}, 10-20s {e[200:400].mean():+.3f}, 20-40s {e[400:800].mean():+.3f}, bias at 10s {o[200,2]:+.3f}g'
    out+=f'\n   start peak {max(P):.2f}, worst mean 6-10s {max(Q):.3f} 10-20s {max(R):.3f}'
    for s in('shake65','shake100'):
        e=load(f'w_start/{s}.{v}')[:,1]-np.load('w_start/shake.npy');out+=f'\n   {s} 1-5s {e[980:1060].mean():+.3f} 5-20s {e[1060:1360].mean():+.3f}'
    return out
for v in('w0','w1','w2','w3'):print(stats(v))
