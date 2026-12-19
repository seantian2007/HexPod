import json, numpy as np, cv2, csv, datetime, math
U='/mnt/user-data/uploads/HexPod/'
rows=sum((json.load(open(U+f'lapvid/t2_{i}.json')) for i in range(4)),[])
T=np.array([r[0] for r in rows]); X=np.array([np.nan if r[1] is None else r[1] for r in rows]); Y=np.array([np.nan if r[2] is None else r[2] for r in rows])
A=np.array([r[5] for r in rows])
W = {'AB':(1.9,-133.0),'BC':(-71.0,-205.6),'DE':(-123.5,-136.3),'EF':(-194.5,-135.6),'GH':(-270.1,-205.0),'HI':(-269.8,-153.0),'IJ':(-211.8,-12.3),'JA':(0,0)}
I = {'AB':(148,212),'BC':(322,133),'DE':(415,232),'EF':(590,240),'GH':(735,150),'HI':(755,222),'IJ':(712,420),'JA':(40,425)}
H,_=cv2.findHomography(np.array(list(I.values()),np.float32),np.array(list(W.values()),np.float32),0)
ok=~np.isnan(X)
P=np.full((len(T),2),np.nan); P[ok]=cv2.perspectiveTransform(np.stack([X[ok],Y[ok]],1)[None].astype(np.float32),H)[0]*10  # mm, x=E, y=N
np.save('P.npy',P); np.save('T.npy',T)
print('tracked', ok.mean().round(3), 'area med', np.median(A[ok]))
# log
D=U+'code/logs/exp4_formal_20261212_200126/'
ev=[json.loads(l) for l in open(D+'events.jsonl')]
fr=[(e['frame'],e['t']) for e in ev if e.get('frame') is not None and e.get('t')]
fr=np.array(fr,float); a,b=np.polyfit(fr[:,0],fr[:,1],1); print('frame period s',a)
v0=datetime.datetime(2026,12,13,1,2,3,tzinfo=datetime.timezone.utc).timestamp()
F={}
with open(D+'20261212_200126.csv') as fh:
    r=csv.DictReader(fh)
    cols=['frame','vx','vy','w','odo_x','odo_y','odo_yaw','imu_yaw','probe']
    data={c:[] for c in cols}
    for row in r:
        try: vals=[float(row[c]) for c in cols]
        except: continue
        for c,v in zip(cols,vals): data[c].append(v)
F={c:np.array(v) for c,v in data.items()}
F['tv']=a*F['frame']+b-v0      # video time of each log frame
np.savez('F.npz',**F)
# sync check: speed in video vs moving flag in log
sp=np.r_[0,np.hypot(*np.diff(P,axis=0).T)]
mv=np.interp(T, F['tv'], (np.abs(F['vx'])+np.abs(F['vy'])+np.abs(F['w'])>1e-3).astype(float))
best=None
for off in np.arange(-10,10.1,0.5):
    m=np.interp(T+off, F['tv'], (np.abs(F['vx'])+np.abs(F['vy'])>1e-3).astype(float))
    g=~np.isnan(sp)
    c=np.corrcoef(m[g], np.minimum(sp[g],30))[0,1]
    if best is None or c>best[1]: best=(off,c)
print('best offset (video t + off = log tv)', best)
