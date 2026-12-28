import sys,hashlib,math,statistics as st,collections
sys.path.insert(0, str(__import__("pathlib").Path(__file__).parents[1]))
import turn_climb_error as T
from pathlib import Path
import numpy as np
seen=set(); rows=[]; samples=collections.defaultdict(list); names=[]
orig=T.find_periods
for p in sorted(Path('test-data').rglob('*.igc')):
    L=p.read_text(errors='replace').splitlines()
    if not any(l.startswith('LXLVGA ') for l in L): continue
    fx=T.read_flight(L)
    if not fx or len(fx)<60: continue
    h=hashlib.sha256('\n'.join(l for l in L if l[:1]=='B').encode()).digest()
    if h in seen: continue
    seen.add(h); hw=next((l.split(':')[1] for l in L if l.startswith('HFRHW')),'?')
    g={};cur=None
    for l in L:
        if l[:1]=='B':
            t=int(l[1:3])*3600+int(l[3:5])*60+int(l[5:7]); cur=t+86400 if fx and t<fx[0][0]-40000 else t
        elif l.startswith('LXLVGA ') and cur:
            f=dict(x.split('=') for x in l.split()[1:])
            if f['RV']=='1' and f['FV']=='1': g[cur]=[float(f['R']),float(f['F']),None,None]
        elif l.startswith('LXLVGR ') and cur in g:
            f=dict(x.split('=') for x in l.split()[1:])
            if f['LO']!='NA': g[cur][2:]=[float(f['LO']),float(f['HI'])]
    # recover period times by re-running with index hook
    n=len(fx)
    src=[]
    def hook(fixes):
        import types
        return None
    idx=[]
    # duplicate of period(): capture (kind,i,j) through error/seconds match is fragile, so patch statistics.mean
    real=T.statistics.mean
    for q in orig(fx):
        if q: idx.append(q)
    rows.append((hw,p.name,h,fx,g,idx))
print('flights',len(rows))
# recompute period limits directly
def periods(fx):
    out=[]; n=len(fx); tr=[0];gp=[0]
    for a,b in zip(fx,fx[1:]):
        k=b[0]-a[0]>2; tr.append(tr[-1]+(0 if k else (b[3]-a[3]+180)%360-180)); gp.append(gp[-1]+k)
    c=[0]*n;s=[0]*n;e=0
    for i in range(n):
        while e<n-1 and fx[e][0]-fx[i][0]<30:e+=1
        if fx[e][0]-fx[i][0]<30 or gp[e]!=gp[i]:continue
        if abs(tr[e]-tr[i])>=360:
            for k in range(i,e+1):c[k]=1
        elif max(abs(tr[k]-tr[i]) for k in range(i,e+1))<45:
            for k in range(i,e+1):s[k]=1
    for kind,m in(('circling',c),('straight',s)):
        i=0
        while i<n:
            if not m[i]:i+=1;continue
            l=i
            while l+1<n and m[l+1] and gp[l+1]==gp[i]:l+=1
            a=i
            while a<l:
                b=next((k for k in range(a,l) if fx[k][0]-fx[a][0]>=60),l); T_=fx[b][0]-fx[a][0]; part=fx[a:b+1]
                if T_>=40 and st.mean(f[2] for f in part)>=5 and min(f[4] for f in part)>-9.9:
                    err=(sum(fx[k][4]*(fx[k][0]-fx[k-1][0]) for k in range(a+1,b+1))-(fx[b][1]-fx[a][1]))/T_
                    out.append((kind,a,b,err,T_))
                a=b
            i=l+1
    return out
P=[]
for hw,name,h,fx,g,_ in rows:
    for kind,a,b,err,T_ in periods(fx):
        v=[g[fx[k][0]] for k in range(a,b+1) if fx[k][0] in g]
        if len(v)<30: continue
        v=[x for x in v if x[2] is not None]; R=np.array([x[0] for x in v]);F=np.array([x[1] for x in v])
        samples[kind].extend(R); 
        P.append((kind,hw,name,err,T_,R.mean(),R.std(),F.std(),(abs(R-1)>.065).mean(),np.mean([x[3]-x[2] for x in v]), R[abs(R-1)<=.065].mean() if (abs(R-1)<=.065).any() else np.nan))
print(collections.Counter((p[0],p[1]) for p in P))
for k in('circling','straight'):
    A=[p for p in P if p[0]==k]; R=np.array(samples[k])
    q=lambda i:np.percentile([p[i] for p in A],[10,50,90]).round(3)
    print(k,'n',len(A),'err',np.average([p[3] for p in A],weights=[p[4] for p in A]).round(3)); print('  mean R',q(5),'sd raw',q(6),'sd 0.5s',q(7),'reject frac',q(8),'range/s',q(9))
    print('  raw R pct 1,5,25,50,75,95,99',np.percentile(R,[1,5,25,50,75,95,99]).round(3),'mean',R.mean().round(4),'accepted mean',R[abs(R-1)<=.065].mean().round(4))
A=np.array([[p[3],p[5],p[6],p[7],p[8],1.*(p[0]=='circling')] for p in P])
print('corr err vs meanR,sdraw,sdF,reject,circ',[np.corrcoef(A[:,0],A[:,i])[0,1].round(2) for i in range(1,6)])
edges=[0,.04,.07,.1,.14,.2,.3,9]
for k in('circling','straight'):
    for lo,hi in zip(edges,edges[1:]):
        X=[p for p in P if p[0]==k and lo<=p[6]<hi]
        if len(X)>=4: print(f'{k:9} raw sd {lo}-{hi}: n={len(X)} err={np.mean([p[3] for p in X]):+.3f} meanR={np.mean([p[5] for p in X]):.3f} reject={np.mean([p[8] for p in X]):.2f}')
X=np.c_[A[:,2],A[:,5],np.ones(len(A))]; b,*_=np.linalg.lstsq(X,A[:,0],rcond=None); print('err ~ %.2f*sdraw %+.2f*circling %+.2f'%tuple(b))
print('--- predicted from what the filter keeps')
D=np.array([[p[3],p[5]-p[10],p[4],1.*(p[0]=='circling')] for p in P if np.isfinite(p[10])])
print('corr',np.corrcoef(D[:,0],D[:,1])[0,1].round(2)); b,*_=np.linalg.lstsq(np.c_[D[:,1],np.ones(len(D))],D[:,0],rcond=None); print('slope per 0.01 g %.3f intercept %.3f'%(b[0]/100,b[1]))
for hw in sorted({p[1] for p in P}): print(hw,{k:np.round(np.mean([p[3] for p in P if p[1]==hw and p[0]==k]),3) for k in('circling','straight')})
