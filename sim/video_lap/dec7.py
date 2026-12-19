import numpy as np, json, math
exec(open('dec6.py').read().split("# for each walk span")[0])
def at(t0,t1):
    m=(T>=t0-1e-6)&(T<=t1+1e-6)
    if m.sum()==0: m=np.abs(T-(t0+t1)/2)<=0.5
    return np.nanmedian(P[m],0)
R=[]
for (ws,we) in wsp:
    if set(kind[ws:we])!={'walkF'}: continue
    prev=[s for s in spans if s[1]<=ws]; nxt=[s for s in spans if s[0]>=we]
    if not prev or not nxt: continue
    ps0,pe0=prev[-1]; ps1,pe1=nxt[0]
    if tv[ps1]-tv[we]<1.0 or tv[ws]-tv[pe0-1]>0.5: continue
    # quiet before previous probe? need the previous walk end -> previous probe start window
    pw=[w for w in wsp if w[1]<=ps0]
    if not pw or tv[ps0]-tv[pw[-1][1]]<1.0: continue
    q0=at(tv[pw[-1][1]]+0.4, tv[ps0]-0.05)      # quiet before previous probe
    e0=at(tv[pe0-1]-0.5, tv[ws])                  # end of previous probe (just before walk)
    q1=at(tv[we]+0.4, tv[ps1]-0.05)              # quiet after this walk
    y=iyat(tv[ws])
    dxw=np.diff(ox[ws-1:we+1]); dyw=np.diff(oy[ws-1:we+1]); yy=np.radians(oyaw[ws-1:we])
    bx=float((np.cos(yy)*dxw+np.sin(yy)*dyw).sum())
    R.append(dict(bx=bx,probe=tobody(e0-q0,tv[ws],y),walk=tobody(q1-e0,tv[ws],y),cyc=tobody(q1-q0,tv[ws],y),code=int(pr[ps0:pe0].max())))
W=np.array([r['walk'] for r in R]); Pp=np.array([r['probe'] for r in R]); C=np.array([r['cyc'] for r in R]); bx=np.array([r['bx'] for r in R])
rng=np.random.default_rng(0)
def ci(x): b=[np.median(x[rng.integers(0,len(x),len(x))]) for _ in range(2000)]; return np.percentile(b,[2.5,97.5])
print('cycles',len(R),'odo median %.1f'%np.median(bx))
for name,X in (('probe',Pp[:,0]),('walk-odo',W[:,0]-bx),('cycle-odo',C[:,0]-bx),('probe left',Pp[:,1]),('walk left',W[:,1])):
    lo,hi=ci(X); print(f'{name:10s} median {np.median(X):6.1f}  95% CI [{lo:5.1f},{hi:5.1f}]  mean(clip±40) {np.mean(np.clip(X,-40,40)):5.1f}')
print('cycle sum ratio', (C[:,0].sum()/bx.sum()).round(3))
