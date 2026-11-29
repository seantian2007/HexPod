import csv, math, json, os, sys, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from style import LOGS
L = LOGS + os.sep
RUN=sys.argv[1] if len(sys.argv)>1 else '20261128_220025'
ODO=float(sys.argv[2]) if len(sys.argv)>2 else 0.955; SL=0.60; SR=0.83
r=list(csv.DictReader(open(L+RUN+'.csv')))
t0=int(r[0]['t_ms']); x=y=0.0; pose=[]
# in-place turns >= 45 deg: robot.turn() walks/strafes back by turn_shift(); the shift itself is not in the
# commanded odometry, so add it here (else the compensation moves would count twice)
TS_R=(-37.5,-50.0); TS_L=(0.0,0.0)
blocks=[];cur=None
for i,q in enumerate(r):
    rot=abs(float(q['w']))>1e-3 and abs(float(q['vx']))<0.5 and abs(float(q['vy']))<0.5
    tt=int(q['t_ms'])/1000
    if rot:
        if cur and tt-cur[2]<3: cur[1]=i; cur[2]=tt
        else:
            cur=[i,i,tt]; blocks.append(cur)
shift_at={}
for a,b,_ in blocks:
    turned=float(r[b]['imu_yaw'])-float(r[max(a-1,0)]['imu_yaw'])
    if abs(turned)>=45:
        sx,sy=TS_R if turned<0 else TS_L; k=abs(turned)/90; an=math.radians(-turned)
        fx=k*(sx*math.cos(an)-sy*math.sin(an)); fy=k*(sx*math.sin(an)+sy*math.cos(an))
        shift_at[b]=(fx,fy); print('turn',round(turned,1),'at t',round((int(r[b]['t_ms'])-int(r[0]['t_ms']))/1000,1),'shift',round(fx),round(fy))
for i in range(len(r)):
    yaw=math.radians(float(r[i]['imu_yaw']))
    if i>0:
        a=r[i-1]; b=r[i]
        dx=float(b['odo_x'])-float(a['odo_x']); dy=float(b['odo_y'])-float(a['odo_y'])
        th=math.radians(float(a['odo_yaw']))
        bx= dx*math.cos(th)+dy*math.sin(th); by=-dx*math.sin(th)+dy*math.cos(th)
        vx=float(b['vx']); vy=float(b['vy'])
        if math.hypot(dx,dy)>20: bx=by=0.0
        if abs(vx)>0.5 and abs(vy)<abs(vx): f,l=ODO*math.copysign(math.hypot(bx,by),bx),0.0
        else: f,l=0.0,(SL if by>0 else SR)*by
        x+= f*math.cos(yaw)-l*math.sin(yaw); y+= f*math.sin(yaw)+l*math.cos(yaw)
    if i in shift_at:
        fx,fy=shift_at[i]
        x+= fx*math.cos(yaw)-fy*math.sin(yaw); y+= fx*math.sin(yaw)+fy*math.cos(yaw)
    pose.append((x,y,yaw,(int(r[i]['t_ms'])-t0)/1000))
segs=[];cur=None
for i,q in enumerate(r):
    ph=int(q['probe'] or 0)
    if ph in (2,7) and cur is None: cur=dict(i0=i,S=False)
    if cur is not None:
        if ph==7: cur['S']=True
        if ph in (3,0):
            j=i-1; cur.update(j=j,ext=float(r[j]['probe_ext']),c12=float(r[j]['th12']),c9=float(r[j]['th9']))
            segs.append(cur);cur=None
pts=[];prevF=False
for s in segs:
    e=s['ext']
    if s['S']: kind='S'
    elif abs(s['c9'])>1: kind='F'
    elif s['c12']<-5: kind='A'
    elif s['c12']>5: kind='P'
    else: kind='L'
    if kind=='S': continue
    if kind=='F':
        hit=e<79 and not prevF; prevF=e<79
        if not hit: continue
        bxy=(225.5+e-27,130.2)
    else:
        prevF=False
        if e>=94.6: continue
        bxy=({'L':0,'A':60,'P':-60}[kind],260.4+(e-20)/0.89)
    px,py,yaw,t=pose[s['j']]
    c,sn=math.cos(yaw),math.sin(yaw)
    pts.append(dict(kind=kind,t=t,ext=e,yaw=math.degrees(yaw),w=[px+c*bxy[0]-sn*bxy[1],py+sn*bxy[0]+c*bxy[1]]))
json.dump(dict(pose=pose[::10],pts=pts,T=pose[-1][3]),open(os.path.join(HERE, f'recon_{RUN}_{ODO}.json'),'w'))
print('frames',len(r),'dur s',round(pose[-1][3]),'probes kept',len(pts))
for p in pts: print(f"{p['t']:7.1f} {p['kind']} ext={p['ext']:5.1f} yaw={p['yaw']:7.1f} w=({p['w'][0]:7.0f},{p['w'][1]:7.0f})")
