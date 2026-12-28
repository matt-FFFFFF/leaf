import json,numpy as np,collections
V=('ship','wide','free8'); k=np.ones(20)/20
def load(p): return np.fromfile(p,'<f4').reshape(-1,4)
for cold in(0,1):
    G=collections.defaultdict(lambda:collections.defaultdict(list)); off=6000 if cold else 0
    for c in json.load(open('w_328/cases.json')):
        t=np.load(f"w_328/{c['name']}.npz"); tr=np.convolve(t['climb'],k)[:len(t['climb'])][off:]
        for v in V:
            o=load(f"w_328/{c['name']}.{'C' if cold else ''}{v}"); e=o[:,0]-tr[:len(o)]; ok=np.isfinite(e); K=(c['error'],str(c['tau']),v)
            if cold: G[K]['first5'].append(e[600:6000][ok[600:6000]]); G[K]['raw0'].append(e[200:1200][ok[200:1200]])
            for kind in('circling','straight'):
                m=t[kind][off:][:len(o)]&ok; m[:1200 if cold else 2400]=False; G[K][kind].append(e[m])
            m=ok.copy(); m[:1200 if cold else 2400]=False; q=e[m]; G[K]['min'].append(q[:len(q)//1200*1200].reshape(-1,1200).mean(1)); G[K]['use'].append(o[2400:,3])
            G[K]['late'].append(e[ok][-6000:])
    print(('COLD START 4 min into flight' if cold else 'FULL FLIGHT'),': circling / straight / spread / worst 1 min / learning %',' / 0.5-5 min / last 5 min' if cold else '')
    for K in sorted(G,key=lambda a:(a[0],a[1]!='None',-int(a[1]) if a[1]!='None' else 0,V.index(a[2]))):
        g={a:np.concatenate(b) for a,b in G[K].items()}; f=np.r_[g['circling'],g['straight']]
        print(f"{K[0]:9}{K[1]:5}{K[2]:6}{g['circling'].mean():+6.2f}{g['straight'].mean():+6.2f}{f.std():6.2f}{abs(g['min']).max():6.2f}{100*g['use'].mean():5.0f}",f"{g['first5'].mean():+6.2f}{g['late'].mean():+6.2f}" if cold else '')
D=collections.defaultdict(list)
for name,b,g,tau in json.load(open('w_stress/cases.json')):
    c=np.load(f'w_stress/{name}.npy');tr=np.convolve(c,k)[:len(c)]
    for v in V:
        e=load(f'w_stress/{name}.{v}')[:,0]-tr; s=lambda a,z:e[a*20:z*20]
        D[b,g,tau,v].append([s(120,180).mean(),s(190,234).mean(),s(242,262).mean(),s(262,420).mean(),abs(s(262,420).mean()),s(262,420).std()])
print('STRESS bank gust tau: before / spiral / 20 s after / later / later per-run abs / spread')
for K,x in D.items():print(K[0],K[1],f'{K[2]:5}{K[3]:6}',*('%+.2f'%i for i in np.mean(x,0)))
for s in('shake65','shake100'):
    for v in V:
        o=load(f'w_start/{s}.{v}');e=o[:,1]-np.load('w_start/shake.npy');print(s,v,'after: 1-5s %+.2f, 5-20s %+.2f, 20-60s %+.2f'%(e[980:1060].mean(),e[1060:1360].mean(),e[1360:2160].mean()))
