import numpy as np, json, math
exec(open('dec4.py').read().split("def rep(")[0].replace("print('imu->course","_=('"))
P=np.load('P.npy')
def med(t0,t1):
    m=(T>=t0)&(T<=t1); return np.nanmedian(P[m],0) if m.sum()>=2 else None
def tobody(v,t,iyv):
    yw=math.radians(iyv)+c+math.radians(a)*t/60
    return np.array([math.cos(yw)*v[0]+math.sin(yw)*v[1], -math.sin(yw)*v[0]+math.cos(yw)*v[1]])
# still phases: displacement start->end, in body frame
S=[]
for s,e in zip(edges[:-1],edges[1:]):
    if kind[s]!='still' or tv[e-1]-tv[s]<3: continue
    ts,te=tv[s],tv[e-1]; p1=med(ts+0.2,ts+1.2); p2=med(te-1.2,te-0.2)
    if p1 is None or p2 is None: continue
    pr=F['probe'][s:e]; probes=set(int(x) for x in pr if x>0)
    i=s; S.append(dict(t=ts,dur=te-ts,d=tobody(p2-p1,ts,float(np.nanmedian(iy[s:s+20]))),probes=sorted(probes)))
d=np.array([x['d'] for x in S]); print('still phases',len(S),'sum body-frame displacement fwd %.0f left %.0f mm; median fwd %.1f left %.1f; mean fwd %.1f'%(d[:,0].sum(),d[:,1].sum(),np.median(d[:,0]),np.median(d[:,1]),d[:,0].mean()))
from collections import Counter
print('probe codes seen', Counter(p for x in S for p in x['probes']).most_common(10))
for code in sorted(set(p for x in S for p in x['probes'])):
    dd=np.array([x['d'] for x in S if code in x['probes']])
    if len(dd)>=5: print(f'  probe {code}: n {len(dd)} median fwd {np.median(dd[:,0]):5.1f} left {np.median(dd[:,1]):5.1f}  trimmed mean fwd {np.mean(np.clip(dd[:,0],-40,40)):5.1f}')
# random walk check: compare to blocks of no command
B4=json.load(open('blocks4.json'))
