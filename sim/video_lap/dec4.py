import numpy as np, json, math
exec(open('dec3.py').read().split("# odom world frame")[0].replace("print('blocks',len(B))",""))
iy=F['imu_yaw']
for b in B:
    i=np.searchsorted(tv,b['t']); b['iy']=float(np.nanmedian(iy[max(0,i-20):i+1]))
    j=np.searchsorted(tv,b['t']+b['dur']); b['diy']=float(np.nanmedian(iy[j:j+20]))-b['iy']
# fit heading offset: course angle of motion = imu_yaw + off + a*t (+ cmd direction in body)
W=[b for b in B if set(b['ks'])-{'still'} in ({'walkF'},{'walkB'}) and np.linalg.norm(b['tru'])>25]
def body_dir(b): return math.atan2(b['by'],b['bx'])
t=np.array([b['t'] for b in W]); d=np.array([(math.atan2(b['tru'][1],b['tru'][0])-math.radians(b['iy'])-body_dir(b)+math.pi)%(2*math.pi)-math.pi for b in W])
# robust circular linear fit
best=None
for a in np.linspace(-3,3,121):     # deg/min
    r=d-np.radians(a)*t/60; c=math.atan2(np.median(np.sin(r)),np.median(np.cos(r)))
    e=np.median(np.abs((r-c+math.pi)%(2*math.pi)-math.pi))
    if best is None or e<best[0]: best=(e,a,c)
e,a,c=best; print('imu->course offset %.1f deg, drift %.2f deg/min, median abs dev %.1f deg'%(math.degrees(c),a,math.degrees(e)))
rows=[]
for b in B:
    yw=math.radians(b['iy'])+c+math.radians(a)*b['t']/60
    tb=np.array([math.cos(yw)*b['tru'][0]+math.sin(yw)*b['tru'][1], -math.sin(yw)*b['tru'][0]+math.cos(yw)*b['tru'][1]])
    rows.append(dict(b,tb=tb))
def rep(name,sel):
    R=[r for r in rows if sel(r)]
    if not R: return
    bx=np.array([r['bx'] for r in R]); by=np.array([r['by'] for r in R]); tx=np.array([r['tb'][0] for r in R]); ty=np.array([r['tb'][1] for r in R])
    print(f"{name:7s} n {len(R):3d} odo fwd {bx.sum():6.0f} left {by.sum():5.0f} | true fwd {tx.sum():6.0f} left {ty.sum():5.0f} | median per block: odo ({np.median(bx):5.1f},{np.median(by):5.1f}) true ({np.median(tx):5.1f},{np.median(ty):5.1f})  dyaw odo {np.median([r['dyaw'] for r in R]):5.1f} imu {np.median([r['diy'] for r in R]):5.1f}")
only=lambda k:(lambda r:set(r['ks'])-{'still'}=={k})
for k in ('walkF','walkB','strafe','turn'): rep(k,only(k))
rep('left strafe',lambda r:only('strafe')(r) and r['by']>0); rep('right strafe',lambda r:only('strafe')(r) and r['by']<0)
rep('left turn',lambda r:only('turn')(r) and r['dyaw']>0); rep('right turn',lambda r:only('turn')(r) and r['dyaw']<0)
json.dump([dict(t=r['t'],ks=r['ks'],bx=r['bx'],by=r['by'],tbx=float(r['tb'][0]),tby=float(r['tb'][1]),dyaw=r['dyaw'],diy=r['diy'],dur=r['dur']) for r in rows],open('blocks4.json','w'))
