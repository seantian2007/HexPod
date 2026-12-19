import numpy as np, json, math
exec(open('dec.py').read().split("bounds=[0]")[0])
P=np.load('P.npy')
def med(t0,t1):
    m=(T>=t0)&(T<=t1)
    return np.nanmedian(P[m],0) if m.sum()>=3 else None
st=[(s,e) for s,e in zip(edges[:-1],edges[1:]) if kind[s]=='still' and tv[e-1]-tv[s]>=2.0]
B=[]
for (s1,e1),(s2,e2) in zip(st[:-1],st[1:]):
    te1=tv[e1-1]; ts2=tv[s2]
    p1=med(te1-1.5,te1-0.2); p2=med(ts2+0.2,ts2+1.5)
    if p1 is None or p2 is None: continue
    ks=[k for k in kind[e1:s2]]
    seg=slice(e1-1,s2+1)
    dxo=float(ox[s2]-ox[e1-1]); dyo=float(oy[s2]-oy[e1-1])
    yy=np.radians(oyaw[seg][:-1]); dx=np.diff(ox[seg]); dy=np.diff(oy[seg])
    bx=float((np.cos(yy)*dx+np.sin(yy)*dy).sum()); by=float((-np.sin(yy)*dx+np.cos(yy)*dy).sum())
    nF=int(np.sum((np.array(ks[1:])=='walkF')&(np.array(ks[:-1])!='walkF')))+ (ks[0]=='walkF')
    B.append(dict(t=te1,ks=sorted(set(ks)),odo=np.array([dxo,dyo]),tru=(p2-p1),bx=bx,by=by,dyaw=float(oyaw[s2]-oyaw[e1-1]),yaw=float(oyaw[e1-1]),nF=nF,dur=ts2-te1))
print('blocks',len(B))
# odom world frame -> course frame rotation, rolling median over translation blocks
ang=[];tt=[]
for b in B:
    if np.linalg.norm(b['odo'])>30 and np.linalg.norm(b['tru'])>30 and 'turn' not in b['ks']:
        # odom: x fwd at yaw 0, y left; course: x=E,y=N. angle of vector
        d=math.atan2(b['tru'][1],b['tru'][0])-math.atan2(b['odo'][1],b['odo'][0])
        ang.append((d+math.pi)%(2*math.pi)-math.pi); tt.append(b['t'])
ang=np.array(ang); tt=np.array(tt)
def rot(t):
    m=np.abs(tt-t)<300
    a=ang[m] if m.sum()>=5 else ang[np.argsort(np.abs(tt-t))[:9]]
    return math.atan2(np.median(np.sin(a)),np.median(np.cos(a)))
print('rotation odom->course over time (deg):',[round(math.degrees(rot(t)),1) for t in np.linspace(tt[0],tt[-1],8)])
rows=[]
for b in B:
    th=rot(b['t']); c,s=math.cos(th),math.sin(th)
    # true displacement expressed in body frame at block start (odom yaw + th)
    yw=math.radians(b['yaw'])+th
    tb=np.array([math.cos(yw)*b['tru'][0]+math.sin(yw)*b['tru'][1], -math.sin(yw)*b['tru'][0]+math.cos(yw)*b['tru'][1]])
    rows.append(dict(b,tb=tb))
json.dump([dict(t=r['t'],ks=r['ks'],bx=r['bx'],by=r['by'],tbx=float(r['tb'][0]),tby=float(r['tb'][1]),dyaw=r['dyaw'],nF=r['nF']) for r in rows],open('blocks3.json','w'))
def rep(name,sel):
    R=[r for r in rows if sel(r)]
    if not R: return
    bx=np.array([r['bx'] for r in R]); by=np.array([r['by'] for r in R]); tx=np.array([r['tb'][0] for r in R]); ty=np.array([r['tb'][1] for r in R])
    print(f"{name:10s} n {len(R):3d}  odo fwd {bx.sum():7.0f} left {by.sum():6.0f} | true fwd {tx.sum():7.0f} left {ty.sum():6.0f} | per block median dfwd {np.median(tx-bx):6.1f} dleft {np.median(ty-by):6.1f}")
    return bx,by,tx,ty
rep('walkF',lambda r:r['ks']==['still','walkF'] or r['ks']==['walkF'])
rep('walkB',lambda r:set(r['ks'])<= {'walkB','still'} and 'walkB' in r['ks'])
rep('strafe',lambda r:set(r['ks'])<={'strafe','still'} and 'strafe' in r['ks'])
rep('turn',lambda r:set(r['ks'])<={'turn','still'} and 'turn' in r['ks'])
rep('mixed',lambda r:len(set(r['ks'])-{'still'})>1)
rep('none',lambda r:set(r['ks'])=={'still'})
R=[r for r in rows if set(r['ks'])<={'walkF','still'} and 'walkF' in r['ks']]
bx=np.array([r['bx'] for r in R]); tx=np.array([r['tb'][0] for r in R]); ty=np.array([r['tb'][1] for r in R]); nF=np.array([max(r['nF'],1) for r in R])
for lo,hi in ((0,30),(30,60),(60,120),(120,400)):
    m=(bx>=lo)&(bx<hi)
    if m.sum(): print(f'  fwd odo {lo}-{hi}: n {m.sum():3d} med odo {np.median(bx[m]):5.0f} med true {np.median(tx[m]):5.0f} med left {np.median(ty[m]):5.1f}  med ratio {np.median(tx[m]/bx[m]):.2f}')
# robust fit true = s*odo + c*nF
from numpy.linalg import lstsq
m=np.abs(tx-bx)<80
s,c=lstsq(np.c_[bx[m],nF[m]],tx[m],rcond=None)[0]; print('fit (|err|<80, n=%d): true = %.3f*odo + %.1f*calls'%(m.sum(),s,c))
s1=lstsq(bx[m,None],tx[m],rcond=None)[0]; print('scale only: %.3f'%s1[0])
