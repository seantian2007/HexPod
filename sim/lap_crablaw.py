"""Wall-following law from a lap folder steps.csv: right drift per mm at zero steering and steering
efficiency, from the gap EKF probes (gap change over the walk(51) calls between two probes).
    python -m sim.lap_crablaw logs/<lap>/steps.csv ..."""
import csv,glob,sys,numpy as np,math
for f in sys.argv[1:]:
    rows=list(csv.DictReader(open(f)))
    X=[];Y=[]
    last=None; walks=[]
    for x in rows:
        ev=x['ev']
        if ev=='ekf':
            g=float(x['gap'])
            if last is not None and walks:
                D=sum(w[0] for w in walks); tphi=np.mean([math.tan(math.radians(w[1])) for w in walks])
                X.append(tphi); Y.append((g-last)/D)     # gap grows = moved right (away from wall)
            last=g; walks=[]
        elif ev=='walk':
            walks.append((float(x['walked']),float(x['phi'])))
        else:
            last=None; walks=[]
    X=np.array(X);Y=np.array(Y)
    A=np.c_[np.ones_like(X),X]; c,res,_,_=np.linalg.lstsq(A,Y,rcond=None)
    pred=A@c; sd=np.std(Y-pred)
    # right-drift per mm walked (intercept) and steering efficiency (-slope)
    print(f.split('/')[-2], f'n={len(X)} drift(at phi=0)={c[0]:+.3f} mm/mm ({math.degrees(math.atan(c[0])):+.1f} deg)  steer eff={-c[1]:.2f}  resid sd {sd:.3f}  phi range {np.degrees(np.arctan(X.min())):.0f}..{np.degrees(np.arctan(X.max())):.0f}')
