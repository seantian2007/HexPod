import pandas as pd, numpy as np, os
from style import LOGS
EV1=[(22.0,29.6),(40.7,44.4),(53.5,54.7),(64.5,68.3),(75.5,79.4),(85.6,90.7)]
MK2=[8.1,20.4,30.4,41.6,51.6]
def halfcycles(f):
    d=pd.read_csv(os.path.join(LOGS,f)); t=((d.t_ms-d.t_ms.iloc[0])/1000).values
    st=d.stance.values; seg=[]; i=0
    while i<len(d):
        j=i
        while j<len(d) and st[j]==st[i]: j+=1
        if st[i] in (21,42):
            sl=slice(i,j)
            seg.append(dict(t0=t[i],t1=t[j-1],stance=st[i],imax=d.i_mA.values[sl].max(),
                gzstd=d.gz.values[sl].std(),spd=np.hypot(d.vx.values[sl],d.vy.values[sl]).mean(),n=j-i))
        i=j
    return d,t,pd.DataFrame(seg)
def label(df,sess):
    lab=[];ev=[]
    for _,r in df.iterrows():
        e=-1
        if sess==1:
            for k,(a,b) in enumerate(EV1):
                if r.t1>=a and r.t0<=b: e=k
        else:
            for k,m in enumerate(MK2):
                if r.t0-0.3<=m<=r.t1+0.3: e=k
        ev.append(e)
    df['ev']=ev; return df
if __name__=='__main__':
    for s,f in [(1,'20261125_154551.csv'),(2,'20261125_161828.csv')]:
        d,t,df=halfcycles(f); df=label(df,s)
        df['det']=(df.imax>1800)&(df.gzstd>6)
        w=df[df.spd>40]
        print(f,len(df),'moving',len(w),'free',(w.ev<0).sum(),'false',((w.ev<0)&w.det).sum())
        for k in sorted(set(w.ev[w.ev>=0])):
            x=w[w.ev==k]; print('  ev',k,'n_hc',len(x),'imax',x.imax.round().tolist(),'gzstd',x.gzstd.round(1).tolist(),'det',x.det.any())
        print('  free max imax',w[w.ev<0].imax.max(),'free gzstd max', w[w.ev<0].gzstd.max())
        print(w[w.ev<0].sort_values('imax').tail(5)[['t0','imax','gzstd','spd']])
