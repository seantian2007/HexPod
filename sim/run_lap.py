"""Run a whole experiment lap (exp4_formal / exp3_baseline) on the simulated robot, in the field
from a course file, faster than real time.

    python -m sim.run_lap                         # MuJoCo robot, dec12 course, seed 1
    python -m sim.run_lap --seed 4 --kind kin     # the old kinematic model, for comparison
    python -m sim.run_lap --nominal               # MuJoCo with the nominal (not randomized) robot

The lap's log folder (logs/exp4_formal_<date>_<time>/) gets the usual files plus truth_pose.csv
(true body pose per frame) and sim.json (model, seed, randomized parameters, true end pose).
"""
import argparse
import builtins
import json
import math
import os
import sys
import time as _wall   # real time: this module also gets the virtual clock as `time`

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def course_walls(path):
    """Wall segments (mm) from a course file: wall A along +x from (0, 0), turns + = right."""
    tr = json.load(open(path))
    P, h = [(0.0, 0.0)], 0.0
    for L, t in zip(tr['walls'], tr['turns']):
        P.append((P[-1][0] + 10 * L * math.cos(math.radians(h)), P[-1][1] + 10 * L * math.sin(math.radians(h))))
        h -= t
    P[-1] = P[0]                       # close the small tape misclosure
    heights = {i: 10 * v for i, v in enumerate(tr.get('heights_cm', [])) if v is not None}
    return list(zip(P[:-1], P[1:])), heights, tr


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--which', default='exp4_formal', choices=['exp4_formal', 'exp3_baseline'])
    ap.add_argument('--course', default='dec12_course.json')
    ap.add_argument('--kind', default='mj', choices=['mj', 'kin'])
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--nominal', action='store_true', help='MuJoCo: no randomized parameters')
    ap.add_argument('--speed', type=float, default=20.0, help='max simulated seconds per real second')
    ap.add_argument('--bias', default=None, help='MuJoCo: json with the fitted bias model (sim/fit_cma.py)')
    ap.add_argument('--gait', default='ripple')
    ap.add_argument('--output', default='logs', help='directory for experiment logs')
    ap.add_argument('--friction', type=float, help='MuJoCo foot-floor sliding friction')
    ap.add_argument('--strategy', choices=['early', 'late'], help='inject a false G corner on the B-start home course')
    ap.add_argument('--rot', type=float, default=0.0,
                    help='rotate the course by this many deg (the carpet friction axes stay on world x / y)')
    a, rest = ap.parse_known_args()
    rest = rest + ['--gait', a.gait]

    os.chdir(ROOT)
    sys.path.insert(0, ROOT)
    sys.argv = [a.which + '.py'] + rest + ['--no-view']
    import exp_follow, x8_follow, x9_loop          # noqa: F401  (imported before the clock swap)
    import utils.robot as ur
    from utils.robot import Robot as _R
    from .harness import make_link
    if a.strategy:
        from .corner_faults import install
        install(a.strategy)

    walls, heights, tr = course_walls(a.course)
    cr, sr = math.cos(math.radians(a.rot)), math.sin(math.radians(a.rot))
    rot = lambda p: (cr * p[0] - sr * p[1], sr * p[0] + cr * p[1])
    walls = [(rot(p), rot(q)) for p, q in walls]
    kw = {'gait': a.gait}
    if a.kind == 'mj':
        kw['randomize'] = not a.nominal
        if a.bias:
            kw['bias'] = json.load(open(a.bias))['params']
        if a.friction is not None:
            if a.bias:
                kw['bias'].update(mu_x=a.friction, mu_y=a.friction)
            else:
                kw['friction'] = a.friction
    else:
        kw['slip'] = lambda h: 10.0
    link, clock = make_link(a.kind, walls=walls, heights=heights, seed=a.seed, max_speed=a.speed, **kw)
    st = tr['start']
    if a.kind == 'mj':
        sx, sy = rot((10 * st['from_prev_wall_cm'], -10 * st['from_wall_cm']))
        link.place(sx, sy, st['nose_toward_wall_deg'] + a.rot)
    else:
        link.X, link.Y, link.yaw = 10 * st['from_prev_wall_cm'], -10 * st['from_wall_cm'], st['nose_toward_wall_deg']
        link.turn_shift = _R.turn_shift
    ur.get_ready = lambda link, gait: None
    # Ray probes reply quickly. Physical probes report only after the leg
    # completes its lift, extension and return, so keep the firmware timeout.
    if a.kind != 'mj' or os.environ.get('SIM_PHYS_PROBE', '0') in ('0', ''):
        ur.PROBE_REPLY_S = 2.0
    exp_follow.open_link = lambda args: link
    builtins.input = lambda prompt='': ''

    # remember the run folder so sim.json lands next to the lap's files
    from utils import runlog
    made = {}
    _init = runlog.RunLog.__init__
    def init(self, *x, **k):
        _init(self, *x, folder=a.output, **k)
        made['dir'] = self.dir
    runlog.RunLog.__init__ = init

    t0 = _wall.time()
    params = getattr(getattr(link, 'sim', None), 'params', {})
    print(f'sim lap: {a.kind}, seed {a.seed}, params ' +
          json.dumps({k: (round(v, 3) if isinstance(v, float) else None if hasattr(v, 'tolist') else v)
                      for k, v in params.items()}), flush=True)
    err = None
    try:
        exp_follow.run_lap(a.which, a.which, cal=(a.which == 'exp4_formal'))
    except (Exception, SystemExit) as e:  # keep diagnostics without hiding a failed invocation
        err = repr(e)
        print('lap ended with', err, flush=True)
    info = dict(kind=a.kind, seed=a.seed, course=a.course, nominal=a.nominal, error=err,
                sim_seconds=clock.t, real_seconds=_wall.time() - t0,
                floor_friction=a.friction, striped_floor=getattr(link,'mixed_floor',False),
                active_gyro_bias=getattr(link,'active_bias',False), link_wall_collisions=os.environ.get('SIM_LINK_WALLS')=='1', physical_probes=os.environ.get('SIM_PHYS_PROBE')=='1',
                probe_force_n=float(os.environ.get('SIM_PROBE_FN', '3.0')),
                force_readout=os.environ.get('SIM_FORCE_READOUT')=='1', fixture=a.strategy or None, truth_end=[link.X, link.Y, link.yaw], min_toe=list(getattr(link, 'min_toe', (None, None))),
                params={k: (v.tolist() if hasattr(v, 'tolist') else v) for k, v in params.items()})
    if made.get('dir'):
        json.dump(info, open(os.path.join(made['dir'], 'sim.json'), 'w'), indent=1)
    print(f'sim: {clock.t / 60:.1f} simulated min in {(_wall.time() - t0) / 60:.1f} real min; '
          f'truth end X={link.X:.0f} Y={link.Y:.0f} yaw={link.yaw:.1f}; folder {made.get("dir")}', flush=True)
    if err is not None:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
