"""Run and independently grade startup contact loss in two synthetic polygon rooms.

python benchmarks/formal_lap/startup.py --repo . --workers 4
Writes the manifest, source identity, raw physical strokes, and per-case results to
a new temporary directory by default. Use --output to retain them elsewhere.
"""
import argparse
import json
import math
import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
import tempfile

from grade import grade_lap, write_csv
from run import file_hash, simulate, source_identity


def startup_cases():
    vertices = {
        'rectangle': [(0, 0), (126, 0), (126, -93), (0, -93)],
        'cut_corner': [(0, 0), (141, 0), (141, -86), (89, -138), (0, -138)],
    }
    conditions = [('rectangle', .18, 35), ('cut_corner', .55, 42),
                  ('rectangle', .55, 37), ('cut_corner', .18, 45)]
    cases = []
    for room, friction, seed in conditions:
        points = vertices[room]
        vectors = [(b[0]-a[0], b[1]-a[1]) for a,b in zip(points, points[1:]+points[:1])]
        directions = [math.degrees(math.atan2(y, x)) for x,y in vectors]
        turns = [(a-b+180)%360-180 for a,b in zip(directions, directions[1:]+directions[:1])]
        course = dict(walls=[math.hypot(*v) for v in vectors], turns=turns,
                      start=dict(from_prev_wall_cm=60, from_wall_cm=30, nose_toward_wall_deg=0))
        for fault in ('none', 'startup_middle'):
            cases.append(dict(id=f'{room}_{seed}_{fault}', batch='startup', map=room, seed=seed,
                              rotation_deg=0, floor='uniform', mu_x=friction, mu_y=friction,
                              fault=fault, force_N=2., max_steps=130, phase=0, course=course))
    return cases


def child(repo, output, case):
    dest = output / case['id']
    dest.mkdir()
    env = dict(os.environ, SIM_PHYS_PROBE='1', SIM_FORCE_READOUT='1', SIM_LINK_WALLS='1',
               SIM_ACTIVE_GYRO='1', SIM_PROBE_FN=str(case['force_N']), SIM_FLOOR_STRIPES='0',
               OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', VECLIB_MAXIMUM_THREADS='1',
               MPLCONFIGDIR=str(output/'matplotlib'), PYTHONDONTWRITEBYTECODE='1', PYTHONUNBUFFERED='1')
    command = [sys.executable, str(Path(__file__).resolve()), '--repo', str(repo),
               '--output', str(output), '--case', case['id']]
    with (dest/'stdout').open('w', encoding='utf-8') as log:
        status = subprocess.run(command, cwd=repo, env=env, stdout=log, stderr=subprocess.STDOUT)
    records = list(dest.glob('exp*/sim.json'))
    if len(records) != 1:
        raise RuntimeError(f'{case["id"]} produced no unique simulator result (exit {status.returncode}).')
    run = records[0].parent
    physical = [json.loads(s) for s in (dest/'physical_probes.jsonl').read_text().splitlines()]
    events = [json.loads(s) for s in (run/'events.jsonl').read_text().splitlines()]
    grade, _, _ = grade_lap(case, dest)
    grade.update(mu=case['mu_x'], startup_aligned=any(e.get('step_ev') == 'align' for e in events),
                 genuine_trigger_suppressions=sum(e['masked'] and e['proxy_would_hit'] for e in physical),
                 verified_return=bool(grade['strict'] and grade['probe_timing_alignment']
                                      and grade['both_revisited_face_identities']))
    (dest/'startup_result.json').write_text(json.dumps(grade, indent=2), encoding='utf-8')
    return grade


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo', type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument('--output', type=Path, help='New or empty output directory')
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--case', help=argparse.SUPPRESS)
    args = parser.parse_args()
    repo = args.repo.resolve()
    output = args.output.resolve() if args.output else Path(tempfile.mkdtemp(prefix='hexpod-startup-'))
    cases = startup_cases()
    if args.case:
        case = next(c for c in cases if c['id'] == args.case)
        simulate(repo, output, case)
        return
    output.mkdir(parents=True, exist_ok=True)
    if any(output.iterdir()):
        parser.error(f'Use an empty output directory ({output} already contains files).')
    if args.workers < 1:
        parser.error('--workers must be positive')
    manifest = output/'startup_cases.json'
    manifest.write_text(json.dumps(cases, indent=2), encoding='utf-8')
    identity = source_identity(repo, manifest)
    identity['startup_runner_sha256'] = file_hash(Path(__file__))
    (output/'source.json').write_text(json.dumps(identity, indent=2), encoding='utf-8')
    print(f'Writing startup trials to {output}', flush=True)
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        grades = list(pool.map(lambda case: child(repo, output, case), cases))
    write_csv(output/'startup_results.csv', grades)
    for g in grades:
        print(g['id'], 'aligned', g['startup_aligned'], 'verified return', g['verified_return'],
              'walls', g['physical_witnesses'], 'stop', g['stop'])


if __name__ == '__main__':
    main()
