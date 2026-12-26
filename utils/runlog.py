"""Raw-data log for the Dec 12 experiments: one folder per run, everything needed to redo the
analysis offline.

    run = RunLog('exp4_formal', link, args)      # creates logs/exp4_formal_<date>_<time>/
    bot = Robot(link, folder=run.dir)            # 50 Hz frames -> <run>/<date>_<time>.csv
    run.attach(bot)                              # every probe -> events.jsonl
    run.ev('turn_start', wall=2)                 # any annotation the script wants to keep
    run.save_json('summary.json', {...})
    run.close()

What ends up in the run folder:
  <date>_<time>.csv  every control frame the robot streamed (odometry, IMU, current, joints) = the
                     same file the X1-X9 scripts wrote to logs/
  events.jsonl       one JSON object per line, in time order:
                       {"t": .., "frame": .., "esp": "<text>"}   every log line from the ESP32
                       {"t": .., "frame": .., "ev": "probe", "side": .., "contact": .., "ext": .., ...}
                       {"t": .., "frame": .., "ev": "<kind>", ...}  annotations (steps, corners, ruler)
                     "frame" = number of the newest control frame when the line was written, so every
                     event can be matched to the frame log.
  config.json        the script's arguments, every calibration constant in use, the git commit
  *.csv / *.json     the script's own results (written by the script)
"""
import json
import math
import os
import subprocess
import threading
import time


def _clean(v):
    """JSON-safe: nan / inf -> None, tuples -> lists, numbers rounded a little."""
    if isinstance(v, float):
        return None if (math.isnan(v) or math.isinf(v)) else round(v, 4)
    if isinstance(v, dict):
        return {str(k): _clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_clean(x) for x in v]
    return v


def module_constants(mod):
    """UPPER_CASE numbers / tuples / strings of a module: the calibration it runs with."""
    out = {}
    for k, v in vars(mod).items():
        if k.isupper() and isinstance(v, (int, float, str, tuple, list)):
            out[k] = v
    return out


def git_commit():
    try:
        h = subprocess.run(['git', 'rev-parse', '--short', 'HEAD'], capture_output=True, text=True, timeout=5)
        d = subprocess.run(['git', 'status', '--porcelain'], capture_output=True, text=True, timeout=5)
        return h.stdout.strip() + ('+changes' if d.stdout.strip() else '')
    except Exception:
        return None


class RunLog:
    def __init__(self, name, link, args=None, folder='logs'):
        self.stamp = time.strftime('%Y%m%d_%H%M%S')
        self.dir = os.path.join(folder, f'{name}_{self.stamp}')
        os.makedirs(self.dir, exist_ok=True)
        self.link = link
        self.ctx = {}                       # added to every event (e.g. wall index, calibration block)
        self._lock = threading.Lock()
        self._fh = open(os.path.join(self.dir, 'events.jsonl'), 'a')
        orig = link.on_line

        def on_line(text):                  # keep every ESP32 line, then print as before
            self._write({'esp': text})
            orig(text)
        link.on_line = on_line
        self.config = dict(name=name, stamp=self.stamp, git=git_commit(),
                           args=vars(args) if args is not None else None)
        self.ev('run_start', name=name)

    def frame_no(self):
        f = self.link.frame
        return int(f['frame']) if f is not None and 'frame' in f else None

    def _write(self, obj):
        rec = dict(t=round(time.time(), 3), frame=self.frame_no())
        for k, v in obj.items():
            rec[k + '_' if k in ('t', 'frame') else k] = v     # e.g. a corner's own 't' -> 't_'
        line = json.dumps(_clean(rec))
        with self._lock:
            if self._fh:
                self._fh.write(line + '\n')
                self._fh.flush()

    def ev(self, *kind, **kw):
        """ev('name', key=value, ...): one annotation line (kind is positional, so a field may be called 'kind')."""
        rec = dict(ev=kind[0])
        rec.update(self.ctx)
        for k, v in kw.items():
            rec['step_ev' if k == 'ev' else k] = v              # a follower step row has its own 'ev'
        self._write(rec)

    def attach(self, bot):
        """Log every probe the robot makes (whoever asks for it: follower, wall_angle, sweep...)."""
        orig = bot.probe

        def probe(side='L', thresh_ma=150, max_mm=95, lift_mm=50, v_fast=20, slow_from=0, reach=None):
            frame_start = self.frame_no()
            r = orig(side, thresh_ma, max_mm, lift_mm, v_fast, slow_from, reach)
            f = self.link.frame or {}
            r['probe_frame'] = int(f['frame']) if 'frame' in f else None
            self.ev('probe', side=side, lift=lift_mm, max_mm=max_mm, v_fast=v_fast, reach=reach,
                    thresh_ma=thresh_ma, slow_from=slow_from,
                    frame_start=frame_start, frame_end=r['probe_frame'],
                    contact=int(r['contact']), ext=r['ext'], gap=r['gap'], by=r.get('by'),
                    x=r.get('x'), y=r.get('y'), z=r.get('z'), contact_point=r.get('contact_point'),
                    base=r.get('base'), peak=r.get('peak'),
                    odo=[f.get('odo_x'), f.get('odo_y'), f.get('odo_yaw')], imu_yaw=f.get('imu_yaw'))
            return r
        bot.probe = probe
        self.bot = bot

    def add_config(self, **kw):
        self.config.update(kw)
        self.save_json('config.json', self.config)

    def save_json(self, name, obj):
        with open(os.path.join(self.dir, name), 'w') as fh:
            json.dump(_clean(obj), fh, indent=1)

    def save_csv(self, name, rows):
        if not rows:
            return
        import csv
        keys = []
        for r in rows:
            keys += [k for k in r if k not in keys]
        with open(os.path.join(self.dir, name), 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)

    def close(self):
        self.ev('run_end')
        with self._lock:
            if self._fh:
                self._fh.close()
                self._fh = None


def ask_number(prompt, allow_blank=False):
    """input() that wants a number; q quits (KeyboardInterrupt), Enter = None if allow_blank."""
    while True:
        s = input(prompt).strip()
        if s.lower() == 'q':
            raise KeyboardInterrupt
        if allow_blank and s == '':
            return None
        try:
            return float(s)
        except ValueError:
            print('  a number please (q = quit' + (', Enter = skip' if allow_blank else '') + ')')
