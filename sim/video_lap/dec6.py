import numpy as np, json, math
exec(open('dec5.py').read().split("# still phases")[0])
pr=F['probe']
U='/mnt/user-data/uploads/HexPod/code/logs/exp4_formal_20261212_200126/'
ev=[json.loads(l) for l in open(U+'events.jsonl')]
fr0=F['frame']
def ti(frame): return float(np.interp(frame,fr0,tv))
def iyat(t): i=np.searchsorted(tv,t); return float(np.nanmedian(iy[max(0,i-10):i+1]))
mov=(np.abs(F['vx'])+np.abs(F['vy'])+np.abs(F['w']))>1e-3
# probe spans
spans=[];i=0;n=len(pr)
while i<n:
    if pr[i]>0:
        j=i
        while j<n and pr[j]>0: j+=1
        spans.append((i,j)); i=j
    else: i+=1
print('probe spans',len(spans))
# walk spans
wsp=[];i=0
while i<n:
    if mov[i]:
        j=i
        while j<n and mov[j]: j+=1
        wsp.append((i,j)); i=j
    else: i+=1
# for each walk span that is a pure forward walk, followed by a probe span: positions
R=[]
for (ws,we) in wsp:
    k=set(kind[ws:we])
    if k!={'walkF'}: continue
    nxt=[s for s in spans if s[0]>=we]
    if not nxt: continue
    ps,pe=nxt[0]
    prev=[s for s in spans if s[1]<=ws]
    if not prev: continue
    t_ws,t_we,t_ps,t_pe=tv[ws],tv[we],tv[ps],tv[pe-1]
    t_prev_end=tv[prev[-1][1]-1]
    if t_ws-t_prev_end<1.0 or t_ps-t_we<1.0: continue
    nxt2=[s for s in spans if s[0]>pe]+[None]
    a0=med(t_prev_end+0.2,t_ws-0.1); a1=med(t_we+0.3,t_ps-0.1)
    t_after_end=min(t_pe+3.0, tv[nxt2[0][0]]-0.1) if nxt2[0] else t_pe+3
    a2=med(t_pe+0.3,t_after_end)
    if a0 is None or a1 is None or a2 is None: continue
    y=iyat(t_ws)
    dxw=np.diff(ox[ws-1:we+1]); dyw=np.diff(oy[ws-1:we+1]); yy=np.radians(oyaw[ws-1:we])
    bx=float((np.cos(yy)*dxw+np.sin(yy)*dyw).sum())
    R.append(dict(bx=bx,walk=tobody(a1-a0,t_ws,y),probe=tobody(a2-a1,t_ws,y),pcode=int(np.max(pr[ps:pe])),pdur=t_pe-t_ps))
W=np.array([r['walk'] for r in R]); Pp=np.array([r['probe'] for r in R]); bx=np.array([r['bx'] for r in R])
print('walk+probe pairs',len(R),' odo median %.1f'%np.median(bx))
print('walk  true: median fwd %.1f left %.1f | sum fwd %.0f vs odo %.0f  ratio %.3f'%(np.median(W[:,0]),np.median(W[:,1]),W[:,0].sum(),bx.sum(),W[:,0].sum()/bx.sum()))
print('probe true: median fwd %.1f left %.1f | trimmed mean fwd %.1f | sum fwd %.0f'%(np.median(Pp[:,0]),np.median(Pp[:,1]),np.mean(np.clip(Pp[:,0],-30,30)),Pp[:,0].sum()))
tot=W[:,0]+Pp[:,0]; print('walk+probe per call: median %.1f, ratio (sum) %.3f'%(np.median(tot),tot.sum()/bx.sum()))
# bootstrap CI
rng=np.random.default_rng(0); bs=[np.median(Pp[rng.integers(0,len(Pp),len(Pp)),0]) for _ in range(2000)]; print('probe fwd median 95%% CI [%.1f, %.1f]'%tuple(np.percentile(bs,[2.5,97.5])))
bs=[np.median(W[rng.integers(0,len(W),len(W)),0]-bx[rng.integers(0,1,1)]*0) for _ in range(1)]
dW=W[:,0]-bx; bs=[np.median(dW[rng.integers(0,len(dW),len(dW))]) for _ in range(2000)]; print('walk true-odo median %.1f, 95%% CI [%.1f, %.1f]'%(np.median(dW),*np.percentile(bs,[2.5,97.5])))
from collections import Counter; print(Counter(r['pcode'] for r in R))
