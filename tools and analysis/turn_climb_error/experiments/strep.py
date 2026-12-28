import numpy as np,json,collections
k=np.ones(20)/20;D=collections.defaultdict(list)
for name,b,g,tau in json.load(open('w_stress/cases.json')):
    c=np.load(f'w_stress/{name}.npy');tr=np.convolve(c,k)[:len(c)]
    for v in('cur','gate','free','fix'):
        o=np.fromfile(f'w_stress/{name}.{v}','<f4').reshape(-1,4);e=o[:,0]-tr
        s=lambda a,z:e[a*20:z*20]
        D[b,g,tau,v].append([s(120,180).mean(),s(190,234).mean(),s(242,262).mean(),s(262,420).mean(),s(262,420).std(),abs(s(242,420)).max(),o[250*20,2]])
print('bank gust tau  variant: before / in spiral / first 20 s after / later / later spread / peak after / learned g')
for K,x in D.items():print(K[0],K[1],f'{K[2]:5}{K[3]:7}',*('%+.2f'%i for i in np.mean(x,0)))
