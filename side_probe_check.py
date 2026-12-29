"""Check side contacts while standing beside a straight wall on the left.

Run from code/ with the robot on its experiment WiFi: python side_probe_check.py
Record two A/P/L sets without walking. The per-frame CSV and probes.csv share
frame numbers in logs/side_probe_check_<timestamp>/.
"""
import argparse
import csv
import math
from datetime import datetime
from pathlib import Path

from utils.contact_geometry import CONTACT_SIGMA, TOE_L2, reported_point
from utils.esp_link import ROBOT_IP, UdpLink
from utils.robot import Robot
from x9_loop import BATT_STOP_V, TURN_LINE, TURN_NEAR

LIMIT = 52
FIELDS = ('triplet', 'side', 'frame_start', 'frame_end', 'max_mm', 'lift_mm', 'threshold_mA',
          'contact', 'by', 'ext_mm', 'toe_x_mm', 'toe_y_mm', 'toe_z_mm', 'gap_mm',
          'base_mA', 'peak_mA', 'center_residual_mm', 'repeat_change_mm', 'status')


def collect(bot, stream):
    table = csv.DictWriter(stream, fieldnames=FIELDS)
    table.writeheader()
    previous = {}
    for triplet in (1, 2):
        gaps = {}
        for side in ('A', 'P', 'L'):
            row = dict(triplet=triplet, side=side, max_mm=LIMIT, lift_mm=50, threshold_mA=150)
            try:
                before = bot._frame()
                if not all(math.isfinite(before[k]) for k in ('frame', 'v_bus', 'i_mA', 'imu_yaw')):
                    raise ValueError('telemetry missing')
                row['frame_start'] = int(before['frame'])
                if before['v_bus'] < BATT_STOP_V:
                    raise ValueError(f"standing voltage {before['v_bus']:.2f} V below {BATT_STOP_V:.1f} V")
                # One numbered firmware request only. Losing its reply stops this check.
                line = bot._probe_once(side, 150, LIMIT, 50, 20, 0, None)
                if line is None:
                    raise TimeoutError('no probe reply')
                if not line.startswith(f'probe side={side} '):
                    raise ValueError('unexpected probe reply')
                r = dict(word.split('=', 1) for word in line.split() if '=' in word)
                row.update(contact=r['contact'], by=r['by'], ext_mm=float(r['ext']),
                           base_mA=float(r['base']), peak_mA=float(r['peak']))
                if not all(math.isfinite(row[key]) for key in ('base_mA', 'peak_mA', 'ext_mm')):
                    raise ValueError('non-finite current or extension in probe reply')
                if r['contact'] != '1' or r['by'] != 'current':
                    raise ValueError(f"probe ended by {r['by']} (contact={r['contact']})")
                point = reported_point(r)
                if point is None:
                    raise ValueError('no valid toe coordinates')
                row['toe_x_mm'], row['toe_y_mm'], row['toe_z_mm'] = point
                gap = point[1] - TOE_L2[1]
                row['gap_mm'] = round(gap, 3)
                if gap <= TURN_NEAR or not 0 <= row['ext_mm'] <= LIMIT + 0.4:
                    raise ValueError('contact too near or outside the requested stroke')
                if side in previous:
                    row['repeat_change_mm'] = round(gap - previous[side], 3)
                    if abs(gap - previous[side]) > CONTACT_SIGMA:
                        raise ValueError('repeated contact changed')
                gaps[side] = gap
                if side == 'L':
                    residual = gap - (gaps['A'] + gaps['P']) / 2
                    row['center_residual_mm'] = round(residual, 3)
                    if abs(residual) > TURN_LINE:
                        raise ValueError('middle point disagrees with the A/P line')
                after = bot._frame()
                if int(after['frame']) <= row['frame_start']:
                    raise ValueError('no new telemetry during probe')
                row['status'] = 'ok'
            except (OSError, RuntimeError, ValueError, KeyError, TimeoutError) as exc:
                row['status'] = str(exc)
            except KeyboardInterrupt:
                row['status'] = 'interrupted'
            finally:
                end = bot.link.frame or {}
                row['frame_end'] = end.get('frame')
                table.writerow(row)
                stream.flush()
            print(f"  {triplet} {side}  gap={row.get('gap_mm', '---')} mm  {row['status']}")
            if row['status'] != 'ok':
                return False
        previous = gaps
    return True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default=ROBOT_IP, help='robot IP on its experiment WiFi')
    args = parser.parse_args(argv)
    folder = Path('logs') / datetime.now().strftime('side_probe_check_%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True)
    print(f'Place the robot beside a straight wall on its left, as for a formal start. Logs: {folder}')
    link = UdpLink(args.host)
    bot = Robot(link, record=False, gait='ripple')
    try:
        bot.log_path = link.start_recording(str(folder))
        with (folder / 'probes.csv').open('w', newline='') as stream:
            bot.ready()
            passed = collect(bot, stream)
        print('Two consistent stationary sets recorded.' if passed else 'Stopped at first unresolved stroke.')
        return 0 if passed else 1
    finally:
        bot.close()  # zero sticks, finish the frame log, send the park request, close the link


if __name__ == '__main__':
    raise SystemExit(main())
