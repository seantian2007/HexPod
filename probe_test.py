"""Wall probe test (stage 8, experiment X5) on the stage 8 firmware.

Run from code/, robot on the floor, WiFi joined:
    python3 probe_test.py --thresh 0 --n 5            # X5a: no wall, learn the free-air current
    python3 probe_test.py --n 10                      # X5b: wall at a known distance, side probe (L2)
    python3 probe_test.py --side F --n 10             # front probe (L1)
    python3 probe_test.py --side S --reach 50 --n 10  # X8 sweep: where the left wall ENDS
                                                      #   (type how far L2's toe is PAST the wall end)
    python3 probe_test.py --thresh 150 --max 95 --lift 50

Each round: you type the true gap (mm) between the probing toe and the wall, measured
horizontally with the robot standing; -1 = no wall. The script sends one probe, waits for
the result line and prints found vs true. Every round is also saved to
logs/probe_<date>_<time>.csv, and with --record the per-frame data goes to logs/ as usual.

thresh 0 never stops on current: the toe moves out the full --max (or until the 1.5 A hard
limit). Use it ONLY without a wall, to see how much the current moves in free air.
"""
import argparse
import csv
import os
import threading
import time

from utils.esp_link import add_link_args, open_link
from walk_test import get_ready

RATE = 20


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--reach', type=float, default=50, help='side S: mm L2 goes out to the left before sweeping back (0..70)')
    ap.add_argument('--side', choices=['L', 'F', 'H', 'A', 'P', 'S'], default='L',
                    help='L = leg L2 to the left, F / H = L1 / R1 forward, A / P = L2 left with the toe 60 mm forward / back')
    ap.add_argument('--thresh', type=float, default=150, help='mA above free air = contact; 0 = never')
    ap.add_argument('--max', type=float, default=95, help='mm the toe moves out at most (10..95)')
    ap.add_argument('--lift', type=float, default=50, help='mm the toe lifts first (10..50; side L up to 150; above 60 the body slides 30 mm right first)')
    ap.add_argument('--n', type=int, default=10, help='rounds')
    ap.add_argument('--record', action='store_true', help='also save per-frame data to logs/')
    add_link_args(ap)
    args = ap.parse_args()

    link = open_link(args)
    done = threading.Event()

    def keep_alive():
        """Zero sticks at RATE Hz so the ESP32 does not time out."""
        seq = 0
        while not done.is_set():
            seq += 1
            link.send(f'C,{seq},0,0,0')
            time.sleep(1 / RATE)

    os.makedirs('logs', exist_ok=True)
    out_path = os.path.join('logs', time.strftime('probe_%Y%m%d_%H%M%S.csv'))
    rows = []
    try:
        if args.serial:
            link.wait_for('READY', 5)
        get_ready(link, 'tripod')
        threading.Thread(target=keep_alive, daemon=True).start()
        if args.record:
            path = link.start_recording()
            if path:
                print(f'recording -> {path}')
        for k in range(1, args.n + 1):
            q = ('L2 toe PAST the wall end along the body, mm (-1 = no end in reach, q = quit): '
                 if args.side == 'S' else 'true gap toe -> wall in mm (-1 = no wall, q = quit): ')
            s = input(f'\n[{k}/{args.n}] {q}').strip()
            if s.lower() == 'q':
                break
            true_gap = float(s)
            if args.side == 'S':
                link.probe('S', args.thresh, min(args.max if args.max != 95 else 130, 130), args.lift,
                           20, 0, args.reach)
            else:
                link.probe(args.side, args.thresh, args.max, args.lift)
            try:
                link.wait_for('probe ' + args.side, 3)      # "probe L: start ..." or "probe refused"
            except TimeoutError:
                print('no answer to the probe request (refused? check the [esp32] lines above)')
                continue
            line = link.wait_for('probe side=', 30)
            r = dict(kv.split('=') for kv in line.split()[1:] if '=' in kv)
            contact, ext = r['contact'] == '1', float(r['ext'])
            if args.side == 'S':                 # ext = sweep length -> past = ext - 20 (start x = +20)
                ext = ext - 20.0 if r['by'] != 'reach' else float('nan')
            if args.side == 'S' and r['by'] == 'reach':
                verdict = 'touched the wall while going OUT (no end here, or reach too far?)'
            elif true_gap < 0:
                verdict = 'FALSE ALARM' if contact else 'ok (no wall)'
            elif not contact:
                verdict = 'MISSED the wall'
            else:
                verdict = f'ok, error {ext - true_gap:+.1f} mm'
            print(f'  contact={int(contact)} ext={ext:.1f} mm  base={r["base"]} peak={r["peak"]} mA  '
                  f'by={r["by"]}  ->  {verdict}')
            rows.append(dict(round=k, side=args.side, thresh=args.thresh, max=args.max, lift=args.lift,
                             true_gap=true_gap, contact=int(contact), ext=ext, base=r['base'],
                             peak=r['peak'], by=r['by'], t=time.strftime('%H:%M:%S')))
    except TimeoutError as e:
        print(f'\n{e}')
    except KeyboardInterrupt:
        print()
    finally:
        if rows:
            with open(out_path, 'w', newline='') as fh:
                w = csv.DictWriter(fh, fieldnames=list(rows[0]))
                w.writeheader()
                w.writerows(rows)
            print(f'\n{len(rows)} rounds -> {out_path}')
        done.set()
        try:
            if link.recording:
                link.stop_recording()
            link.event('B')
            time.sleep(0.5)
            link.close()
        except SystemExit:
            pass


if __name__ == '__main__':
    main()
