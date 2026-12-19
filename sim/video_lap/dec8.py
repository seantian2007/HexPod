import numpy as np, json, math
exec(open('dec7.py').read().split("W=np.array")[0])
# time profile aligned at walk start; true and odom forward (body frame) relative to q0 position (quiet before prev probe)... use e0 baseline instead
st=F.get('state'); 
grid=np.arange(-1.0,6.01,0.5); TR=[];OD=[]
for (ws,we) in wsp:
    if set(kind[ws:we])!={'walkF'}: continue
    nxt=[s for s in spans if s[0]>=we]; prev=[s for s in spans if s[1]<=ws]
    if not prev or not nxt or tv[nxt[0][0]]-tv[we]<1.5: continue
    t0=tv[ws]; y=iyat(t0)
    base=at(tv[prev[-1][1]-1]-0.5,t0)
    tr=[];od=[]
    for g in grid:
        p=np.array([np.interp(t0+g,T,P[:,0]),np.interp(t0+g,T,P[:,1])]); tr.append(tobody(p-base,t0,y)[0])
        i=np.searchsorted(tv,t0+g); i=min(max(i,ws-1),len(ox)-1)
        dx=ox[i]-ox[ws-1]; dy=oy[i]-oy[ws-1]; yy=math.radians(oyaw[ws-1]); od.append(math.cos(yy)*dx+math.sin(yy)*dy)
    TR.append(tr); OD.append(od)
TR=np.array(TR); OD=np.array(OD)
print('n',len(TR),' walk dur median %.2f s'%np.median([tv[we]-tv[ws] for ws,we in wsp if set(kind[ws:we])=={'walkF'}]))
for g,a,b,c in zip(grid,np.median(TR,0),np.median(OD,0),np.mean(np.clip(TR,-60,120),0)): print(f't {g:4.1f}s  true median {a:6.1f} (mean {c:6.1f})  odom {b:6.1f}')
# when does the walker stop? phase / stance columns
import csv
