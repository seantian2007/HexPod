"""IMU bias check: does the accelerometer-tilt gain survive a realistic 20 mg zero-g offset per run?  python -m sim.nn_imu_bias"""
import json, numpy as np, sys

from .nn_variance import build
from .nn_ablation import score, NAMES
rows=json.load(open('sim/data/nn_dataset.json'))
C,M,H,O,Y,G,mv=build(rows); mk=np.isin(mv,['walk','steer','long']); ix={n:i for i,n in enumerate(NAMES)}
means=[ix[c] for c in ('acc_x','acc_y','acc_z')]; sds=[ix[c] for c in ('acc_x_sd','acc_y_sd','acc_z_sd')]
print('acc means', score(np.hstack([C,M[:,means]]),Y,G,mk))
print('acc sds', score(np.hstack([C,M[:,sds]]),Y,G,mk))
rng=np.random.default_rng(1); eps=np.unique(G); bias={e:rng.normal(0,0.2,3) for e in eps}
Mn=M[:,means]+np.array([bias[g] for g in G])+rng.normal(0,0.02,(len(G),3))
print('acc means + 20 mg bias/run', score(np.hstack([C,Mn]),Y,G,mk))
print('std of acc means across calls', M[:,means].std(0), 'mean', M[:,means].mean(0))
first={}
for g,row in zip(G,Mn):
    first.setdefault(g,row)
Mr=Mn-np.array([first[g] for g in G])
print('relative tilt (minus first call), with bias', score(np.hstack([C,Mr]),Y,G,mk))
print('relative tilt + gyro + effort + sds', score(np.hstack([C,Mr,M[:,sds],M[:,[ix[c] for c in ('gyro_dyaw','gyro_z_sd','gyro_x_rms','gyro_y_rms','yaw_res','eff_mean','eff_sd','eff_p95','dur')]]]),Y,G,mk))
