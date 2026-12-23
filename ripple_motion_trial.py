"""Collect and replay matched 51 mm ripple steering trials through the Robot interface."""

import argparse
import csv
import json
import math
from pathlib import Path
import time

import numpy as np

from utils.esp_link import add_link_args, open_link
from utils.motion_model import sim_move, sim_table
from utils.robot import Robot
from utils.runlog import RunLog

STEERING = (0, 10, 20, 30)


def collect(args):
    if args.repeats < 1 or not math.isfinite(args.distance) or args.distance <= 0:
        raise ValueError('repeats and distance must be positive')
    clock = time
    if args.sim:
        from sim.harness import make_link
        bias = json.loads(Path(args.bias).read_text())['params']
        link, clock = make_link('mj', walls=None, seed=args.seed, bias=bias,
                                gait='ripple', max_speed=args.speed, randomize=False)
    else:
        link = open_link(args)

    run = RunLog('ripple_motion', link, args, folder=args.logs)
    robot = Robot(link, folder=run.dir, gait='ripple')
    robot.odo_mode = 'fixed'
    robot.on_event = run.ev
    run.add_config(frames=robot.log_path, steering_deg=STEERING)
    print(f'Run folder: {run.dir}', flush=True)
    try:
        if args.sim:
            clock.sleep(1.0)
        else:
            robot.ready()
            input('Start the overhead recording. With clear floor ahead, clap on camera and press Enter: ')
        frame = robot._frame()
        run.ev('video_sync', sync_frame=frame['frame'], sync_ms=frame.get('t_ms'))
        # Interleave steering angles so a gradual change in the floor or battery
        # does not coincide with a single test angle.
        for repeat in range(1, args.repeats + 1):
            for steer in STEERING:
                run.ctx.update(trial=repeat, trial_steer_deg=steer)
                robot.drift_deg = steer
                print(f'Trial {repeat}/{args.repeats}, steering {steer:+d} deg', flush=True)
                robot.walk(args.distance)
                clock.sleep(1.0)
    finally:
        try:
            robot.close()
        finally:
            run.close()
    return Path(run.dir)


def video_poses(path, initial_heading=None):
    """Read calibrated body-centre poses in millimetres, with CCW-positive yaw."""
    if path.suffix.lower() == '.json':
        if initial_heading is None or not math.isfinite(initial_heading):
            raise ValueError('supply --video-heading-deg for the first pose of sim.video_truth JSON')
        raw = json.loads(path.read_text())
        poses = np.array([[r['t'], r['X'], r['Y'], r['ph']] for r in raw])
        if len(poses):
            # The six leg silhouettes determine orientation modulo 60 degrees.
            # Resolve the absolute heading from a measured initial body direction.
            phase = np.degrees(np.unwrap(np.radians(6 * poses[:, 3]))) / 6
            poses[:, 3] = phase - phase[0] + initial_heading
    else:
        with path.open(newline='') as source:
            poses = np.array([[float(r[k]) for k in ('t_s', 'x_mm', 'y_mm', 'yaw_deg')]
                              for r in csv.DictReader(source)])
    if len(poses) < 2 or not np.isfinite(poses).all() or np.any(np.diff(poses[:, 0]) <= 0):
        raise ValueError('video poses must have finite, strictly increasing timestamps')
    poses[:, 3] = np.degrees(np.unwrap(np.radians(poses[:, 3])))
    return poses


def translation(start, end):
    dx, dy = end[:2] - start[:2]
    c, s = math.cos(math.radians(start[2])), math.sin(math.radians(start[2]))
    return c * dx + s * dy, -s * dx + c * dy


def compare(folder, video=None, video_sync_s=None, initial_heading=None, table_path=None, output=None):
    events = [json.loads(line) for line in (folder / 'events.jsonl').read_text().splitlines()]
    sync = next(e for e in events if e.get('ev') == 'video_sync')
    if video is None:
        with (folder / 'truth_pose.csv').open(newline='') as source:
            truth = {int(r['frame']): np.array([float(r[k]) for k in ('X', 'Y', 'yaw')])
                     for r in csv.DictReader(source)}

        def pose(event, which):
            return truth[int(event[f'{which}_frame'])]
    else:
        poses = video_poses(video, initial_heading)
        if video_sync_s is None or not math.isfinite(video_sync_s):
            raise ValueError('supply --video-sync-s with the video timestamp of the recorded cue')

        def pose(event, which):
            stamp = event.get(f'{which}_ms')
            if stamp is not None and sync.get('sync_ms') is not None:
                elapsed = (stamp - sync['sync_ms']) / 1000.0
            else:
                elapsed = (event[f'{which}_frame'] - sync['sync_frame']) / 50.0
            time_s = video_sync_s + elapsed
            if not poses[0, 0] <= time_s <= poses[-1, 0]:
                raise ValueError(f'video trajectory does not cover {time_s:.3f} s')
            next_row = np.searchsorted(poses[:, 0], time_s)
            if 0 < next_row < len(poses) and poses[next_row, 0] - poses[next_row - 1, 0] > 0.75:
                raise ValueError(f'missing video tracking near {time_s:.3f} s')
            return np.array([np.interp(time_s, poses[:, 0], poses[:, i]) for i in (1, 2, 3)])

    table = sim_table('ripple', table_path)
    rows = []
    for event in events:
        if event.get('ev') != 'motion_end' or event.get('action') != 'walk' or 'trial' not in event:
            continue
        odo = event.get('odo_mm')
        if odo is None:
            raise ValueError('recorded trial has no body-frame odometry')
        measured = translation(pose(event, 'start'), pose(event, 'end'))
        expected, cov = sim_move(table, *odo, action='walk')
        rows.append(dict(trial=event['trial'], steer_deg=event['steer_deg'],
                         start_frame=event['start_frame'], end_frame=event['end_frame'],
                         odo_forward_mm=odo[0], odo_left_mm=odo[1],
                         table_forward_mm=expected[0], table_left_mm=expected[1],
                         truth_forward_mm=measured[0], truth_left_mm=measured[1],
                         table_forward_sd_mm=math.sqrt(cov[0, 0]), table_left_sd_mm=math.sqrt(cov[1, 1])))
    if not rows:
        raise ValueError('no completed trial walks found')
    path = output or folder / 'motion_comparison.csv'
    with path.open('w', newline='') as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    for steer in STEERING:
        group = [r for r in rows if r['steer_deg'] == steer]
        if group:
            metrics = []
            for model in ('odo', 'table'):
                err = np.array([[r[f'{model}_{axis}_mm'] - r[f'truth_{axis}_mm']
                                 for axis in ('forward', 'left')] for r in group])
                rmse = np.sqrt(np.mean(err ** 2, axis=0))
                metrics.append(f'{model} {rmse[0]:.1f}/{rmse[1]:.1f} mm')
            print(f'{steer:2d} deg, n={len(group)}: forward/left RMSE, ' + ', '.join(metrics))
    print(f'Comparison: {path}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    capture = sub.add_parser('collect')
    capture.add_argument('--sim', action='store_true')
    capture.add_argument('--repeats', type=int, default=4)
    capture.add_argument('--distance', type=float, default=51.0)
    capture.add_argument('--seed', type=int, default=1)
    capture.add_argument('--speed', type=float, default=20.0, help='maximum simulation acceleration')
    capture.add_argument('--bias', default='sim/data/fit_cma_run2_final.json')
    capture.add_argument('--logs', default='logs')
    add_link_args(capture)
    replay = sub.add_parser('compare')
    replay.add_argument('folder', type=Path)
    replay.add_argument('--video-poses', type=Path, help='sim.video_truth JSON or calibrated CSV with t_s,x_mm,y_mm,yaw_deg')
    replay.add_argument('--video-sync-s', type=float, help='video timestamp of the recorded sync cue')
    replay.add_argument('--video-heading-deg', type=float,
                        help='measured first-pose heading in the video map frame (required for JSON)')
    replay.add_argument('--motion-table', type=Path, help='evaluate a candidate table without deploying it')
    replay.add_argument('--out', type=Path, help='write the comparison to this CSV')
    args = parser.parse_args()
    if args.command == 'collect':
        folder = collect(args)
        if args.sim:
            compare(folder)
    else:
        compare(args.folder, args.video_poses, args.video_sync_s, args.video_heading_deg,
                args.motion_table, args.out)


if __name__ == '__main__':
    main()
