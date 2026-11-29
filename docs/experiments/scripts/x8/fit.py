import json, math, os, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = {'20261128_163441': dict(turns=[82.0, 224.7, 391.0, 705.0], B=1170),
        '20261128_220025': dict(turns=[198.4, 424.9, 621.0, 942.2], B=1170)}
GMAX = 60.0

def gap_of(p):
    return (p['ext'] - 20) / 0.89

def fit(run, odo):
    d = json.load(open(os.path.join(HERE, f'recon_{run}_{odo}.json'))); P = d['pts']; pose = d['pose']; turns = RUNS[run]['turns']
    seg = lambda t: 'ABCDE'[sum(t > x for x in turns)]
    W = {k: [] for k in 'ABCDE'}; F = []
    for p in P:
        if p['kind'] == 'F':
            F.append(p); continue
        if gap_of(p) <= GMAX:
            W[seg(p['t'])].append(p)
    lines, stat = {}, {}
    for k, v in W.items():
        t0, t1 = min(p['t'] for p in v), max(p['t'] for p in v)
        ys = [math.degrees(q[2]) for q in pose if t0 <= q[3] <= t1]
        h = float(np.median(ys))
        u = np.array([math.cos(math.radians(h)), math.sin(math.radians(h))]); n = np.array([-u[1], u[0]])
        off = np.array([np.array(p['w']) @ n for p in v]); o = float(np.median(off))
        lines[k] = (o * n, u, n, h)
        stat[k] = dict(n=len(v), rms=float(np.sqrt(((off - o) ** 2).mean())), heading=h)
    def inter(a, b):
        c1, d1 = lines[a][0], lines[a][1]; c2, d2 = lines[b][0], lines[b][1]
        t = np.linalg.solve(np.array([d1, -d2]).T, c2 - c1); return c1 + t[0] * d1
    C = [inter('A', 'B'), inter('B', 'C'), inter('C', 'D'), inter('D', 'E')]
    Bt = RUNS[run]['B']
    est = dict(B=float(np.linalg.norm(C[1] - C[0])), C=float(np.linalg.norm(C[2] - C[1])), D=float(np.linalg.norm(C[3] - C[2])))
    truth = dict(B=Bt, C=710.0, D=590.0)
    # align: corner 1 at origin, wall B along +x
    hB = math.radians(lines['B'][3]); R = np.array([[math.cos(-hB), -math.sin(-hB)], [math.sin(-hB), math.cos(-hB)]])
    al = lambda q: R @ (np.array(q) - C[0])
    Tc = [np.array([0, 0]), np.array([Bt, 0]), np.array([Bt, -710]), np.array([Bt + 590, -710])]
    Ca = [al(c) for c in C]
    cerr = [float(np.linalg.norm(a - b)) for a, b in zip(Ca, Tc)]
    angs = []
    for a, b in zip('ABCD', 'BCDE'):
        da = (lines[b][3] - lines[a][3] + 180) % 360 - 180; angs.append(da)
    return dict(run=run, odo=odo, est=est, truth=truth, err={k: est[k] - truth[k] for k in est},
                pct={k: 100 * (est[k] - truth[k]) / truth[k] for k in est}, stat=stat, corners=[c.tolist() for c in Ca],
                truth_corners=[c.tolist() for c in Tc], corner_err=cerr, wall_dir_change=angs,
                pose=[(al(q[:2]).tolist(), q[3]) for q in pose],
                pts={k: [al(p['w']).tolist() for p in v] for k, v in W.items()},
                F=[al(p['w']).tolist() for p in F], lines={k: [al(lines[k][0]).tolist(), (R @ lines[k][1]).tolist()] for k in lines})

if __name__ == '__main__':
    out = {}
    for run in RUNS:
        for odo in ['0.955', '1.17']:
            r = fit(run, odo); out[f'{run}_{odo}'] = r
            print(run, odo, 'len', {k: round(v) for k, v in r['est'].items()}, 'pct', {k: round(v, 1) for k, v in r['pct'].items()},
                  'corner err cm', [round(e / 10, 1) for e in r['corner_err']],
                  'rms', {k: round(v['rms'], 1) for k, v in r['stat'].items()}, 'n', {k: v['n'] for k, v in r['stat'].items()},
                  'dirchg', [round(a, 1) for a in r['wall_dir_change']])
    json.dump(out, open(os.path.join(HERE, 'fits.json'), 'w'))
