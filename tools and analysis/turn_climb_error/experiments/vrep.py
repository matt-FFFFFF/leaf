import json,numpy as np,collections,sys
V=('cur','free','fix'); k=np.ones(20)/20
for w in ('work','w_shift'):
    G=collections.defaultdict(lambda:collections.defaultdict(list))
    for c in json.load(open(w+'/cases.json')):
        if w=='work' and c['tau']==30: continue
        t=np.load(f"{w}/{c['name']}.npz"); tr=np.convolve(t['climb'],k)[:len(t['climb'])]
        for v in V:
            o=np.fromfile(f"{w}/{c['name']}.{v}",'<f4').reshape(-1,4); e=o[:,0]-tr[:len(o)]; ok=np.isfinite(e)
            K=(c['bumpy'],c['error'],str(c['tau']))
            for kind in('circling','straight'):
                m=t[kind][:len(o)]&ok; m[:2400]=False; G[K,v][kind].append(e[m])
            m=ok.copy(); m[:2400]=False; q=e[m]; q=q[:len(q)//1200*1200].reshape(-1,1200).mean(1); G[K,v]['min'].append(q)
            G[K,v]['rest'].append(e[600:1200][ok[600:1200]]); G[K,v]['use'].append(o[2400:,3])
    print(f"\n{w}: mean circling / mean straight / spread / worst 1-min / rest / learn")
    for K in sorted({a for a,_ in G},key=str,reverse=True):
        print('bumpy' if K[0] else 'calm',*K[1:])
        for v in V:
            g={a:np.concatenate(b) for a,b in G[K,v].items()}; f=np.r_[g['circling'],g['straight']]
            print(f"   {v:7}{g['circling'].mean():+6.2f}{g['straight'].mean():+6.2f}{f.std():6.2f}{abs(g['min']).max():6.2f}{g['rest'].mean():+6.2f}{g['use'].mean():6.2f}")
