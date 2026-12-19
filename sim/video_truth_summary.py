"""Summarize sim.video_truth JSONs of the 15 Dec 18 clips into body-frame fwd/left/yaw per move."""
import json,numpy as np
order=['7498','7499','7500','7501','7502','7503','7504','7505','7506','7507','7508','7510','7511','7512','7513']
cmd=[('walk',300)]*3+[('strafe',150)]*3+[('strafe',-150)]*3+[('turn',90)]*3+[('turn',-90)]*3
rows=[]
for b,(mv,a) in zip(order,cmd):
    d=json.load(open(f'/tmp/vs/{b}.json'))
    t=np.array([r['t'] for r in d]); X=np.array([r['X'] for r in d]); Y=np.array([r['Y'] for r in d]); ph=np.array([r['ph'] for r in d])
    dph=(np.diff(ph)+30)%60-30; yaw=np.r_[0,np.cumsum(dph)]
    ns=6 if b=='7498' else 2
    s=slice(0,ns); e=t>=t[-1]-2
    dx,dy=np.median(X[e])-np.median(X[s]),np.median(Y[e])-np.median(Y[s]); dyaw=np.median(yaw[e])-np.median(yaw[s])
    ph0=np.degrees(np.angle(np.mean(np.exp(6j*np.radians(ph[s])))))/6
    cands=ph0+30+60*np.arange(6)
    dirn=np.degrees(np.arctan2(dy,dx))
    if mv=='walk': want=dirn
    elif mv=='strafe': want=dirn-90*np.sign(a)
    else: want=None
    if want is not None:
        a0=cands[np.argmin(abs((cands-want+180)%360-180))]
        # use mid heading for the displacement frame
        am=np.radians(a0+dyaw/2)
        f=np.cos(am)*dx+np.sin(am)*dy; l=-np.sin(am)*dx+np.cos(am)*dy
    else: f=l=np.nan
    sd=np.hypot(np.std(X[e]),np.std(Y[e]))
    rows.append((b,mv,a,f,l,np.hypot(dx,dy),dyaw,sd))
    print(f"{b} {mv:6s}{a:+4d}  fwd {f:+6.0f}  left {l:+6.0f}  |d| {np.hypot(dx,dy):4.0f}  yaw {dyaw:+6.1f}  end-sd {sd:3.0f}")
json.dump(rows,open('/tmp/vs/real.json','w'))
