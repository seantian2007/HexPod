import numpy as np, json, math, csv, datetime
Pm=np.load('Pm.npy'); T=np.load('T.npy'); F=dict(np.load('F.npz'))
U='/mnt/user-data/uploads/HexPod/code/logs/exp4_formal_20261212_200126/'
ev=[json.loads(l) for l in open(U+'events.jsonl')]
fr=np.array([(e['frame'],e['t']) for e in ev if e.get('frame') is not None and e.get('t')],float); a,b=np.polyfit(fr[:,0],fr[:,1],1)
v0=datetime.datetime(2026,12,13,1,2,3,tzinfo=datetime.timezone.utc).timestamp()
cor=list(csv.DictReader(open(U+'corners.csv')))
def tv_of(hms):
    h,m,s=map(int,hms.split(':')); return datetime.datetime(2026,12,12,h,m,s,tzinfo=datetime.timezone(datetime.timedelta(hours=-5))).timestamp()-v0
ct=[tv_of(c['t']) for c in cor]
heads=[179.2,225.1,270.4,0.4,270.5,179.6,270.5,0.3]   # compass headings of walls A..H
def pos(t):
    return np.array([np.interp(t,T,Pm[:,0]),np.interp(t,T,Pm[:,1])])
tv=F['tv']; vx,vy,w=F['vx'],F['vy'],F['w']
ox,oy,oyaw=F['odo_x'],F['odo_y'],F['odo_yaw']
kind=np.where(np.abs(vx)>1e-3,np.where(vx>0,'walkF','walkB'),np.where(np.abs(vy)>1e-3,'strafe',np.where(np.abs(w)>1e-3,'turn','still')))
# runs of equal kind
edges=np.r_[0,np.nonzero(kind[1:]!=kind[:-1])[0]+1,len(kind)]
bounds=[0]+ct+[tv[-1]]
print('wall  odo_fwd  true_along  | true along by phase: walkF walkB strafe turn still')
tot={}
for wi in range(len(bounds)-1):
    t0,t1=bounds[wi]+20,bounds[wi+1]-5          # skip the corner manoeuvre at the start
    if wi==0: t0=bounds[0]+5
    h=math.radians(heads[wi]); u=np.array([math.sin(h),math.cos(h)])
    acc={k:0.0 for k in ('walkF','walkB','strafe','turn','still')}; odo=0.0; odoB=0.0
    for s,e in zip(edges[:-1],edges[1:]):
        ts,te=tv[s],tv[e-1]
        if te<t0 or ts>t1: continue
        ts,te=max(ts,t0),min(te,t1)
        k=kind[s]
        d=pos(te+0.5 if k!='still' else te)-pos(ts-0.5 if k!='still' else ts)
        acc[k]+=float(d@u)
        if k in('walkF','walkB'):
            seg=slice(s,e); dxw=np.diff(ox[seg]); dyw=np.diff(oy[seg]); yy=np.radians(oyaw[seg][:-1])
            bx=np.cos(yy)*dxw+np.sin(yy)*dyw
            if k=='walkF': odo+=bx.sum()
            else: odoB+=bx.sum()
    true=float((pos(t1)-pos(t0))@u)
    print(f"{'ABCDEFGH'[wi]}  {odo:7.0f} {odoB:6.0f}  {true:7.0f}   | " + ' '.join(f'{acc[k]:6.0f}' for k in acc) + f"   ratio true/odo(net) {true/(odo+odoB):.2f}")
