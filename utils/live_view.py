"""Live 2D view of what the robot believes: where it thinks it is, and the map it has built so far.

The same window serves a live run and a replay of a finished one:

    python3 exp4_formal.py ...                       # the window opens by itself when the lap starts
    python3 exp4_formal.py --no-view ...             # no window (the view is still recorded)
    python3 -m utils.live_view logs/exp4_formal_<stamp>       # replay a finished run
    python3 -m utils.live_view                                # replay the newest run in logs/
    python3 -m utils.live_view <run> --png map.png [--at 300] # save one picture (end of run, or at t s)

How it works: during a run, ViewRecorder (a thread inside the experiment) looks at the follower
every 0.2 s and appends what it believes to <run>/view.jsonl: the dead-reckoned pose, the gyro
heading, every wall contact, the fitted wall lines, the corners and what the robot is doing. The
window is a separate process (python3 -m utils.live_view <run> --live) that reads that file as it
grows, so a slow or closed window can never hold up the robot. A replay reads the same file, so it
shows exactly what the live window showed.

What the window shows (cm, in the robot's own frame: origin = body centre at the start, x = the
heading it started with, y = to its left):
  * orange hexapod  = where the robot thinks it is now (nose arrow = gyro heading)
  * grey dashed     = the path it thinks it took
  * dots            = wall contacts: blue side probe (L2), green A/P pair, red front probe (L1)
                      (hollow red = a front contact on the wall that comes next)
  * dark lines      = the walls it has fitted through those contacts, numbered in order
  * black stars     = corners it has found, with the measured turn
  * faint grey      = the tape-measured course (dec12_course.json) placed with the measured start
                      pose, for reference only: the robot never sees it (key t hides it)
Keys: space play/pause, left/right step, up/down speed (replay); t tape map; a auto-zoom; s save PNG.

Wall heights are recorded (field "height" of each wall) but not drawn while SHOW_HEIGHT is False:
the Dec 12 runs use --no-height. Set SHOW_HEIGHT = True to label every wall with its height.
"""
import argparse
import glob
import json
import math
import os
import subprocess
import sys
import threading
import time

SHOW_HEIGHT = False          # True: label each fitted wall with its measured height (lo..hi mm)
SAMPLE_S = 0.2               # recorder: look at the follower this often
POLL_MS = 250                # live window: read the file and redraw this often
VIEW_FILE = 'view.jsonl'

# robot drawing (mm): coxa joints on a regular hexagon of radius 98.4 (rookidroid Macaroon), legs
# radial at 30/90/150 deg, toes about 260 mm from the centre when standing (x8 TOE_RADIUS)
BODY_R = 98.4
TOE_R = 260.0
LEG_DEG = (30, 90, 150, -150, -90, -30)

KIND = {   # contact kind -> (legend, colour, marker)
    'L': ('side probe (L2)', '#2f6fdf', 'o'),
    'A': ('A/P pair (squaring up)', '#2a9d55', 's'),
    'P': ('A/P pair (squaring up)', '#2a9d55', 's'),
    'F': ('front probe (L1)', '#d6332c', '^'),
    'G': ('front probe (L1)', '#d6332c', '^'),
    'S': ('wall end (outside corner)', '#8a5fd1', 'D'),
}
OTHER = ('other probe', '#8a5fd1', 'D')
ROBOT_C = '#f08a24'
WALL_C = '#1d2b44'
TRUTH_C = '#c9ccd1'


# ---------------------------------------------------------------------------------------------
# recording (inside the experiment process)
# ---------------------------------------------------------------------------------------------
def _r(v, n=1):
    try:
        return None if v is None else round(float(v), n)
    except (TypeError, ValueError):
        return None


def activity(st):
    """One plain sentence for a follower step row (x8 Follower.log)."""
    if not st:
        return 'getting ready'
    ev = st.get('ev', '')
    g = st.get('gap', st.get('g'))
    if ev == 'walk':
        return f"walking along the wall ({_r(st.get('walked'), 0):.0f} mm)" if st.get('walked') is not None \
            else 'walking along the wall'
    if ev in ('ekf', 'gap'):
        return f'side probe: wall {g:.0f} mm from the left toe' if isinstance(g, (int, float)) \
            else 'side probe: checking the wall on the left'
    if ev == 'front':
        return f'front leg touched a wall {g:.0f} mm ahead: corner coming' if isinstance(g, (int, float)) \
            else 'front leg touched a wall ahead: corner coming'
    if ev.startswith('front_left') or ev.startswith('shallow'):
        return 'wall ahead-left: checking for a shallow corner'
    if ev.startswith('turn'):
        return 'turning at a corner'
    if ev in ('align', 'start_ap', 'settle_ap', 'refine_ap', 'settle_lp', 'settle_miss', 'ap_reject'):
        return 'squaring up to the wall (A/P probes)'
    if ev.startswith('heading'):
        return 'checking the heading against the wall'
    if ev.startswith('rear') or ev.startswith('cal'):
        return 'calibrating the step length at the corner'
    if ev in ('clear', 'enter', 'seek', 'sweep', 'side_miss'):
        return 'going round an outside corner, looking for the next wall'
    if ev == 'height':
        return 'measuring the wall height'
    return ev.replace('_', ' ') or 'working'


class ViewRecorder:
    """Samples the follower's belief into <run>/view.jsonl and (optionally) opens the live window.

        view = ViewRecorder(run.dir, fol, bot, truth='dec12_course.json', window=True)
        ...  fol.run() ...
        view.stop()

    It only reads the follower (pose, walls, pending, corners, steps, closed) and the newest frame;
    any error inside the thread is swallowed, so the view can never stop a run."""

    def __init__(self, run_dir, fol, bot, truth=None, window=True, start_wall=0):
        self.dir, self.fol, self.bot = run_dir, fol, bot
        self.path = os.path.join(run_dir, VIEW_FILE)
        self._fh = open(self.path, 'a')
        self._seen = {}            # wall n -> last written (yaw, off, pts, height)
        self._last = None
        self._corners = 0
        self._pose = None
        self._base = None          # firmware odometry when the follower's pose last changed
        self._stop = threading.Event()
        tr = None
        if truth and os.path.exists(truth):
            with open(truth) as fh:
                tr = json.load(fh)
        self._write(dict(type='header', run=os.path.basename(os.path.normpath(run_dir)), t0=time.time(),
                         truth=tr, start_wall=start_wall, show_height=SHOW_HEIGHT))
        try:
            self.tick()           # first sample now: the heading the robot starts with (the sim answers
        except Exception:         # Enter at once, so the thread could miss the waiting phase)
            pass
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()
        self.proc = None
        if window:
            try:
                code = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
                err = open(os.path.join(run_dir, 'view_window.log'), 'w')
                self.proc = subprocess.Popen([sys.executable, '-m', 'utils.live_view', os.path.abspath(run_dir),
                                              '--live'], cwd=code, stdout=err, stderr=err,
                                             start_new_session=True)   # Ctrl+C on the run leaves it open
            except Exception as e:
                print(f'live view window did not start ({e}); replay later: python3 -m utils.live_view {run_dir}')

    def _write(self, obj):
        if self._fh:
            self._fh.write(json.dumps(obj, separators=(',', ':')) + '\n')
            self._fh.flush()

    def _live_pose(self, pose, yaw):
        """Pose between the follower's updates: it moves the pose only when a walk has finished, so
        during a walk add the firmware odometry since then (body frame, x the last walk scale)."""
        f = getattr(self.bot.link, 'frame', None) or {}
        try:
            ox, oy, oyaw = float(f['odo_x']), float(f['odo_y']), float(f['odo_yaw'])
        except (KeyError, TypeError, ValueError):
            return pose
        if self._pose != pose or self._base is None:
            self._pose, self._base = pose, (ox, oy, oyaw)
            return pose
        bx, by, byaw = self._base
        c, s = math.cos(math.radians(-byaw)), math.sin(math.radians(-byaw))
        dx, dy = c * (ox - bx) - s * (oy - by), s * (ox - bx) + c * (oy - by)     # body frame at the base
        if math.hypot(dx, dy) > 400:          # odometry reset or a jump: do not guess
            return pose
        scale = 1.0
        for st in reversed(self.fol.steps[-20:]):
            if st.get('scale'):
                scale = float(st['scale'])
                break
        h = self.fol.wall_yaw if getattr(self.fol, 'wall_yaw', None) is not None else yaw
        c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
        return [pose[0] + scale * (c * dx - s * dy), pose[1] + scale * (s * dx + c * dy)]

    def snapshot(self):
        fol = self.fol
        pose = [_r(fol.pose[0]), _r(fol.pose[1])]
        yaw = _r(self.bot.yaw())
        live = self._live_pose(list(pose), yaw or 0.0)
        steps = fol.steps
        rec = dict(pose=pose, live=[_r(live[0]), _r(live[1])], yaw=yaw,
                   wall=len(fol.walls) - 1, doing=activity(steps[-1] if steps else None),
                   pending=[list(p) for p in list(fol.pending)], closed=bool(fol.closed))
        walls = {}
        for w in list(fol.walls):
            key = (w.get('yaw'), w.get('off'), tuple(map(tuple, w['pts'])), json.dumps(w.get('height')))
            if self._seen.get(w['n']) != key:
                self._seen[w['n']] = key
                walls[str(w['n'])] = dict(yaw=_r(w.get('yaw'), 2), off=_r(w.get('off')),
                                          pts=[list(p) for p in w['pts']], height=w.get('height'))
        if walls:
            rec['walls'] = walls
        cs = list(fol.corners)
        if len(cs) != self._corners or (cs and self._last and cs[-1] != self._last.get('_c')):
            rec['corners'] = [dict(n=c['n'], kind=c['kind'], deg=c['corner_deg'], x=c['x'], y=c['y']) for c in cs]
            self._corners = len(cs)
        rec['_c'] = cs[-1] if cs else None
        return rec

    def _changed(self, rec):
        p = self._last
        if p is None or 'walls' in rec or 'corners' in rec:
            return True
        if rec['doing'] != p['doing'] or rec['pending'] != p['pending'] or rec['closed'] != p['closed']:
            return True
        if math.dist(rec['live'], p['live']) > 3 or abs(((rec['yaw'] or 0) - (p['yaw'] or 0) + 180) % 360 - 180) > 0.5:
            return True
        return False

    def tick(self):
        rec = self.snapshot()
        if self._changed(rec):
            self._last = rec
            out = {k: v for k, v in rec.items() if k != '_c'}
            out['t'] = round(time.time(), 2)
            self._write(out)

    def _loop(self):
        while not self._stop.wait(SAMPLE_S):
            try:
                self.tick()
            except Exception:
                pass                  # a list changed while it was read: try again next tick

    def stop(self):
        self._stop.set()
        self._th.join(timeout=2)
        try:
            self.tick()
        except Exception:
            pass
        self._write(dict(type='end', t=round(time.time(), 2)))
        self._fh.close()
        self._fh = None


def start(run_dir, fol, bot, truth=None, window=True):
    """Hook for the experiment scripts: never raises (returns None if the recorder can't start)."""
    try:
        return ViewRecorder(run_dir, fol, bot, truth=truth, window=window)
    except Exception as e:
        print(f'live view off ({e})')
        return None


# ---------------------------------------------------------------------------------------------
# reading a view.jsonl into a timeline of full states
# ---------------------------------------------------------------------------------------------
class Timeline:
    def __init__(self, path):
        self.path = path
        self.header, self.ended = {}, False
        self.states = []           # full state after each record: dict(t, pose, live, yaw, walls, ...)
        self.trail = []            # (t, x, y) follower poses
        self._pos = 0
        self._partial = ''
        self.read()

    def read(self):
        """Read whatever was appended since the last call. True if something new arrived."""
        if not os.path.exists(self.path):
            return False
        with open(self.path) as fh:
            fh.seek(self._pos)
            data = fh.read()
            self._pos = fh.tell()
        if not data:
            return False
        data = self._partial + data
        lines = data.split('\n')
        self._partial = lines.pop()               # a line still being written
        new = False
        was_ended = self.ended
        for ln in lines:
            if not ln.strip():
                continue
            try:
                r = json.loads(ln)
            except ValueError:
                continue
            if r.get('type') == 'header':
                self.header = r
            elif r.get('type') == 'end':
                self.ended = True
                self.t_end = r.get('t')
            else:
                self._add(r)
                new = True
        return new or (self.ended and not was_ended)

    def _add(self, r):
        prev = self.states[-1] if self.states else dict(walls={}, corners=[], pending=[])
        s = dict(prev)
        if 'walls' in r:
            s['walls'] = dict(prev['walls'])
            s['walls'].update({int(k): v for k, v in r['walls'].items()})
        for k in ('t', 'pose', 'live', 'yaw', 'wall', 'doing', 'pending', 'closed', 'corners'):
            if k in r:
                s[k] = r[k]
        if not self.trail or math.dist(self.trail[-1][1:], s['pose']) > 1:
            self.trail.append((s['t'], s['pose'][0], s['pose'][1]))
        s['ntrail'] = len(self.trail)
        self.states.append(s)

    @property
    def t0(self):
        return self.header.get('t0') or (self.states[0]['t'] if self.states else 0.0)

    def index_at(self, t):
        """Last state at or before t (absolute s)."""
        lo, hi = 0, len(self.states) - 1
        if hi < 0:
            return -1
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if self.states[mid]['t'] <= t:
                lo = mid
            else:
                hi = mid - 1
        return lo


def from_frontend_map(folder):
    """An older run without view.jsonl: one final state from frontend_map.json (no pose)."""
    with open(os.path.join(folder, 'frontend_map.json')) as fh:
        m = json.load(fh)
    walls = {w['n']: dict(yaw=w.get('yaw'), off=None, pts=w['pts'], height=w.get('height')) for w in m['walls']}
    corners = [dict(n=c['n'], kind=c['kind'], deg=c['corner_deg'], x=c['x'], y=c['y']) for c in m['corners']]
    return dict(t=0.0, pose=None, live=None, yaw=None, wall=len(walls) - 1, walls=walls, corners=corners,
                pending=[], closed=m.get('closed'), doing='final map only (this run has no view.jsonl)', ntrail=0)


# ---------------------------------------------------------------------------------------------
# geometry
# ---------------------------------------------------------------------------------------------
def truth_walls(tr, yaw0=0.0):
    """Tape-measured walls in the robot's map frame (mm): list of (name, (x0, y0), (x1, y1)).
    dec12_course.json: E/N in cm from the J->A corner, compass headings (clockwise from N), start pose.
    yaw0 = the robot's gyro heading at the start (0 on the robot: the firmware zeroes it; the sim keeps
    its world heading)."""
    st = tr.get('start') or {}
    if 'centre_EN_cm' not in st or 'heading_deg' not in st:
        return []
    P = [(0.0, 0.0)]
    for L, h in zip(tr['walls'], tr['headings_deg']):
        P.append((P[-1][0] + L * math.sin(math.radians(h)), P[-1][1] + L * math.cos(math.radians(h))))
    ce, cn = st['centre_EN_cm']
    h = math.radians(st['heading_deg'])
    fx, fy = math.sin(h), math.cos(h)            # forward (E, N)
    lx, ly = -math.cos(h), math.sin(h)           # left
    c0, s0 = math.cos(math.radians(yaw0)), math.sin(math.radians(yaw0))
    Q = []
    for e, n in P:
        x, y = 10 * ((e - ce) * fx + (n - cn) * fy), 10 * ((e - ce) * lx + (n - cn) * ly)
        Q.append((c0 * x - s0 * y, s0 * x + c0 * y))
    names = tr.get('names') or [str(i + 1) for i in range(len(tr['walls']))]
    return [(names[i], Q[i], Q[i + 1]) for i in range(len(tr['walls']))]


def wall_segment(w, corners_xy):
    """A fitted wall as a segment: its line (direction yaw, offset off or the mean of its points),
    spanning its contacts and the corners at its two ends (projected onto the line)."""
    pts = [(p[0], p[1]) for p in w.get('pts') or []]
    if w.get('yaw') is None:
        return None
    a = math.radians(w['yaw'])
    ux, uy = math.cos(a), math.sin(a)
    nx, ny = -uy, ux
    if w.get('off') is not None:
        off = w['off']
    elif pts:
        off = sum(nx * x + ny * y for x, y in pts) / len(pts)
    else:
        return None
    along = [ux * x + uy * y for x, y in pts + corners_xy]
    if not along:
        return None
    s0, s1 = min(along), max(along)
    if s1 - s0 < 40:                       # one contact: draw a short stub
        m = (s0 + s1) / 2
        s0, s1 = m - 40, m + 40
    return ((s0 * ux + off * nx, s0 * uy + off * ny), (s1 * ux + off * nx, s1 * uy + off * ny))


def robot_shapes(x, y, yaw):
    """Body hexagon, toe points and nose arrow (mm) for a pose."""
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    T = lambda bx, by: (x + c * bx - s * by, y + s * bx + c * by)
    hexa = [T(BODY_R * math.cos(math.radians(d)), BODY_R * math.sin(math.radians(d))) for d in LEG_DEG]
    toes = [T(TOE_R * math.cos(math.radians(d)), TOE_R * math.sin(math.radians(d))) for d in LEG_DEG]
    hips = [T(BODY_R * math.cos(math.radians(d)), BODY_R * math.sin(math.radians(d))) for d in LEG_DEG]
    return hexa, toes, hips, T(0, 0), T(170, 0)


# ---------------------------------------------------------------------------------------------
# the window
# ---------------------------------------------------------------------------------------------
class MapView:
    def __init__(self, folder, live=False, png=None, at=None):
        import matplotlib
        if png:
            matplotlib.use('Agg')
        matplotlib.rcParams['figure.raise_window'] = False   # don't take the focus from the terminal
        import matplotlib.pyplot as plt
        from matplotlib.widgets import Button, Slider
        self.plt = plt
        self.folder = folder
        self.live = live
        self.show_truth = True
        self.auto = True
        self.playing = False
        self.speeds = [1, 2, 5, 10, 20, 50, 100]
        self.speed_i = 3
        self._box = None
        path = os.path.join(folder, VIEW_FILE)
        self.tl = Timeline(path)
        self.static = None
        if not self.tl.states and not live and os.path.exists(os.path.join(folder, 'frontend_map.json')):
            self.static = from_frontend_map(folder)
            tr_path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(folder))), 'dec12_course.json')
            if os.path.exists(tr_path):
                self.tl.header['truth'] = json.load(open(tr_path))
        self.truth, self._yaw0 = [], None
        self.names = (self.tl.header.get('truth') or {}).get('names') or []

        self.fig = plt.figure(figsize=(13, 8.2))
        self.fig.canvas.manager.set_window_title('Hexapod map: ' + os.path.basename(os.path.normpath(folder)))
        self.ax = self.fig.add_axes([0.05, 0.13 if not live else 0.07, 0.62, 0.82])
        self.side = self.fig.add_axes([0.70, 0.07, 0.28, 0.88])
        self.side.axis('off')
        self._setup_map()
        self.slider = None
        if not live and not png and self.static is None and self.tl.states:
            t0, t1 = 0.0, self.tl.states[-1]['t'] - self.tl.t0
            sax = self.fig.add_axes([0.11, 0.035, 0.46, 0.03])
            self.slider = Slider(sax, 'time ', t0, max(t1, 1.0), valinit=t1, valfmt='%.0f s', color=ROBOT_C)
            self.slider.on_changed(lambda v: self.redraw())
            bax = self.fig.add_axes([0.05, 0.03, 0.045, 0.04])
            self.bplay = Button(bax, 'play')
            self.bplay.on_clicked(lambda e: self.toggle_play())
            fax = self.fig.add_axes([0.60, 0.03, 0.07, 0.04])
            self.bspeed = Button(fax, f'{self.speeds[self.speed_i]}x')
            self.bspeed.on_clicked(lambda e: self.faster())
        self.fig.canvas.mpl_connect('key_press_event', self.on_key)
        if png:
            self.redraw(at=at)
            self.fig.savefig(png, dpi=110)
            print(f'saved {png}')
            return
        self.redraw()
        self.timer = self.fig.canvas.new_timer(interval=POLL_MS)
        self.timer.add_callback(self.on_timer)
        self.timer.start()
        plt.show()

    # ----- static parts -----
    def _setup_map(self):
        ax = self.ax
        ax.set_aspect('equal', adjustable='datalim')
        ax.grid(color='#e6e8eb', lw=0.8)
        ax.set_axisbelow(True)
        for sp in ax.spines.values():
            sp.set_color('#b8bcc2')
        ax.tick_params(colors='#555', labelsize=9)
        ax.set_xlabel('x (cm): the heading the robot started with', color='#444')
        ax.set_ylabel('y (cm): to the robot\'s left at the start', color='#444')
        self.truth_art = []
        self._draw_truth(0.0)
        self.trail_ln, = ax.plot([], [], color='#8d939b', lw=1.2, ls=(0, (4, 3)), zorder=3)
        self._setup_rest()

    def start_yaw(self):
        """Gyro heading the robot started with: the last sample before the lap began (Enter)."""
        y = None
        for s in self.tl.states:
            if s.get('doing') != 'getting ready':
                break
            y = s.get('yaw')
        return y if y is not None else 0.0

    def _draw_truth(self, yaw0):
        ax = self.ax
        for a in self.truth_art:
            a.remove()
        self.truth_art = []
        tr = self.tl.header.get('truth')
        self.truth = truth_walls(tr, yaw0) if tr else []
        self._yaw0 = yaw0
        for name, p, q in self.truth:
            ln, = ax.plot([p[0] / 10, q[0] / 10], [p[1] / 10, q[1] / 10], color=TRUTH_C, lw=6,
                          solid_capstyle='round', zorder=1)
            mx, my = (p[0] + q[0]) / 20, (p[1] + q[1]) / 20
            # name on the outside (right of the direction of travel: the wall is on the robot's left)
            dx, dy = q[0] - p[0], q[1] - p[1]
            L = math.hypot(dx, dy) or 1
            tx = ax.text(mx - 9 * dy / L, my + 9 * dx / L, name, color='#a4a9b0', fontsize=10,
                         ha='center', va='center', zorder=1)
            self.truth_art += [ln, tx]

    def _setup_rest(self):
        ax = self.ax
        self.wall_lns, self.wall_txt = [], []
        self.scat = {}
        for k, (lab, col, mk) in list(KIND.items()) + [('?', OTHER)]:
            if lab in [v.get_label() for v in self.scat.values()]:
                self.scat[k] = next(v for v in self.scat.values() if v.get_label() == lab)
                continue
            self.scat[k] = ax.scatter([], [], s=22, color=col, marker=mk, label=lab, zorder=5,
                                      edgecolors='white', linewidths=0.4)
        self.pend = ax.scatter([], [], s=34, facecolors='none', edgecolors=KIND['F'][1], marker='^',
                               linewidths=1.2, zorder=5, label='hollow: contact kept for the next wall')
        self.start_sc = ax.scatter([0], [0], s=70, facecolors='white', edgecolors=ROBOT_C, linewidths=2,
                                   zorder=6, label='start')
        ax.annotate('start', (0, 0), xytext=(0, -14), textcoords='offset points', ha='center',
                    fontsize=8.5, color='#a35400', zorder=6)
        self.corner_sc = ax.scatter([], [], s=150, marker='*', color='#111', zorder=6, label='corner found')
        self.corner_txt = []
        from matplotlib.patches import Polygon
        self.body = Polygon([[0, 0]] * 6, closed=True, fc=ROBOT_C, ec='#a35400', lw=1.2, zorder=8, alpha=0.95)
        ax.add_patch(self.body)
        self.legs = [ax.plot([], [], color='#a35400', lw=1.6, zorder=7)[0] for _ in LEG_DEG]
        self.toes = ax.scatter([], [], s=16, color='#a35400', zorder=8)
        self.nose = None
        # legend: robot, path, walls, then contacts
        from matplotlib.lines import Line2D
        from matplotlib.patches import Patch
        handles = [Patch(fc=ROBOT_C, ec='#a35400', label='robot: where it thinks it is'),
                   Line2D([], [], color='#8d939b', lw=1.2, ls=(0, (4, 3)), label='path it thinks it took'),
                   Line2D([], [], color=WALL_C, lw=3, label='walls it has fitted (numbered)'),
                   self.start_sc, self.corner_sc]
        seen = set()
        for k in ('L', 'A', 'F', 'S'):
            handles.append(self.scat[k])
            seen.add(k)
        handles.append(self.pend)
        if self.tl.header.get('truth'):
            handles.append(Line2D([], [], color=TRUTH_C, lw=6, label='tape-measured course (reference)'))
        self.side.legend(handles=handles, loc='lower left', fontsize=9, frameon=False,
                         bbox_to_anchor=(0.0, 0.0), borderaxespad=0.0, handlelength=2.2)
        self.title = self.side.text(0, 1.0, '', fontsize=15, weight='bold', va='top', color='#1d2b44',
                                    transform=self.side.transAxes)
        self.sub = self.side.text(0, 0.955, '', fontsize=9, va='top', color='#777', transform=self.side.transAxes)
        self.status = self.side.text(0, 0.89, '', fontsize=10.5, va='top', color='#222', linespacing=1.55,
                                     transform=self.side.transAxes, family='DejaVu Sans')
        self.keys = self.side.text(0, 0.60, '', fontsize=8.5, va='top', color='#888', linespacing=1.4,
                                   transform=self.side.transAxes)

    # ----- per frame -----
    def current(self, at=None):
        if self.static is not None:
            return self.static, 0
        if not self.tl.states:
            return None, -1
        if self.live:
            return self.tl.states[-1], len(self.tl.states) - 1
        if at is not None:
            t = self.tl.t0 + at
        elif self.slider is not None:
            t = self.tl.t0 + self.slider.val
        else:
            t = self.tl.states[-1]['t']
        i = self.tl.index_at(t)
        return self.tl.states[i], i

    def wall_name(self, n):
        if not self.names:
            return str(n)
        k = (self.tl.header.get('start_wall') or 0) + n
        return self.names[k % len(self.names)]

    def redraw(self, at=None):
        s, i = self.current(at)
        ax = self.ax
        if self.static is None and self.tl.header.get('truth'):
            y0 = self.start_yaw()
            if self._yaw0 is None or abs(y0 - self._yaw0) > 0.05:
                self._draw_truth(y0)
        for a in self.truth_art:
            a.set_visible(self.show_truth)
        for a in self.wall_lns + self.wall_txt + self.corner_txt:
            a.remove()
        self.wall_lns, self.wall_txt, self.corner_txt = [], [], []
        if self.nose is not None:
            self.nose.remove()
            self.nose = None
        xs, ys = [], []
        if self.show_truth:
            for _, p, q in self.truth:
                xs += [p[0], q[0]]
                ys += [p[1], q[1]]
        if s is None:
            self.title.set_text('waiting for the run...')
            self.fig.canvas.draw_idle()
            return
        # trail
        tr = self.tl.trail[:s.get('ntrail', 0)]
        if s.get('live'):
            tr = tr + [(0, s['live'][0], s['live'][1])]
        self.trail_ln.set_data([p[1] / 10 for p in tr], [p[2] / 10 for p in tr])
        xs += [p[1] for p in tr]
        ys += [p[2] for p in tr]
        # contacts
        groups = {}
        for n, w in s['walls'].items():
            for p in w.get('pts') or []:
                k = p[2] if len(p) > 2 and p[2] in KIND else '?'
                groups.setdefault(id(self.scat[k]), (self.scat[k], []))[1].append(p)
        for sc in set(self.scat.values()):
            pts = groups.get(id(sc), (sc, []))[1]
            sc.set_offsets([[p[0] / 10, p[1] / 10] for p in pts] or [[math.nan, math.nan]])
            xs += [p[0] for p in pts]
            ys += [p[1] for p in pts]
        pend = s.get('pending') or []
        self.pend.set_offsets([[p[0] / 10, p[1] / 10] for p in pend] or [[math.nan, math.nan]])
        self.pend.set_edgecolors([(KIND.get(p[2]) or OTHER)[1] if len(p) > 2 else OTHER[1] for p in pend] or ['none'])
        # corners
        cs_all = s.get('corners') or []
        cs = [c for c in cs_all if c.get('x') is not None and c.get('y') is not None]   # a corner can lack a place
        self.corner_sc.set_offsets([[c['x'] / 10, c['y'] / 10] for c in cs] or [[math.nan, math.nan]])
        for c in cs:
            kind = 'right' if (c.get('deg') or 0) < 0 else 'left'
            ang = f"{abs(c['deg']):.0f}° {kind}" if c.get('deg') is not None else ''
            # label outside the room: along the mean left normal of the two walls (the walls are on the left)
            ys_ = [s['walls'].get(k, {}).get('yaw') for k in (c['n'] - 1, c['n'])]
            ys_ = [math.radians(v) for v in ys_ if v is not None]
            if ys_:
                nx = sum(-math.sin(v) for v in ys_)
                ny = sum(math.cos(v) for v in ys_)
                L = math.hypot(nx, ny) or 1
                ox, oy = 11 * nx / L, 11 * ny / L
            else:
                ox, oy = 0, -9
            self.corner_txt.append(ax.text(c['x'] / 10 + ox, c['y'] / 10 + oy, f"C{c['n']}  {ang}",
                                           fontsize=8.5, color='#111', ha='center', va='center', zorder=9,
                                           bbox=dict(boxstyle='round,pad=0.2', fc='white', ec='none', alpha=0.8)))
        # walls: wall n starts at corner n and ends at corner n+1 (corner n joins walls n-1 and n)
        cxy = {c['n']: (c['x'], c['y']) for c in cs}
        for n in sorted(s['walls']):
            w = s['walls'][n]
            ends = [cxy[k] for k in (n, n + 1) if k in cxy]
            seg = wall_segment(w, ends)
            if seg is None:
                continue
            (x0, y0), (x1, y1) = seg
            current = (n == s.get('wall')) and not s.get('closed')
            ln, = ax.plot([x0 / 10, x1 / 10], [y0 / 10, y1 / 10], color=WALL_C, lw=3.2 if not current else 3.6,
                          solid_capstyle='round', zorder=4, alpha=1.0 if not current else 0.75)
            self.wall_lns.append(ln)
            dx, dy = x1 - x0, y1 - y0
            L = math.hypot(dx, dy) or 1
            lab = f'{n}'
            if len(ends) == 2:
                lab += f' · {L / 10:.0f} cm'
            if SHOW_HEIGHT and w.get('height'):
                h = w['height']
                lab += f"\nh {h['lo']}–{h['hi']} mm" if h.get('hi') is not None else f"\nh > {h['lo']} mm"
            # label on the robot's side of the wall (right of the wall direction = inside the room)
            mx, my = (x0 + x1) / 2 + 110 * dy / L, (y0 + y1) / 2 - 110 * dx / L
            self.wall_txt.append(ax.text(mx / 10, my / 10, lab, color=WALL_C, fontsize=9, weight='bold',
                                         ha='center', va='center', zorder=9,
                                         bbox=dict(boxstyle='circle,pad=0.25' if len(ends) < 2 else
                                                   'round,pad=0.25', fc='white', ec=WALL_C, lw=0.8)))
            xs += [x0, x1]
            ys += [y0, y1]
        # robot
        pos = s.get('live') or s.get('pose')
        if pos is not None and s.get('yaw') is not None:
            hexa, toes, hips, c0, tip = robot_shapes(pos[0], pos[1], s['yaw'])
            self.body.set_xy([[p[0] / 10, p[1] / 10] for p in hexa])
            self.body.set_visible(True)
            for ln, h, t in zip(self.legs, hips, toes):
                ln.set_data([h[0] / 10, t[0] / 10], [h[1] / 10, t[1] / 10])
            self.toes.set_offsets([[t[0] / 10, t[1] / 10] for t in toes])
            self.nose = ax.annotate('', xy=(tip[0] / 10, tip[1] / 10), xytext=(c0[0] / 10, c0[1] / 10),
                                    arrowprops=dict(arrowstyle='-|>', color='#5a2d00', lw=2), zorder=10)
            xs += [t[0] for t in toes]
            ys += [t[1] for t in toes]
        else:
            self.body.set_visible(False)
            for ln in self.legs:
                ln.set_data([], [])
            self.toes.set_offsets([[math.nan, math.nan]])
        # zoom: grow only (no jitter), unless auto-zoom is off
        if self.auto and xs:
            box = [min(xs) / 10 - 25, max(xs) / 10 + 25, min(ys) / 10 - 25, max(ys) / 10 + 25]
            if self._box is not None and self.live:
                box = [min(box[0], self._box[0]), max(box[1], self._box[1]),
                       min(box[2], self._box[2]), max(box[3], self._box[3])]
            if box != self._box:
                self._box = box
                ax.set_xlim(box[0], box[1])
                ax.set_ylim(box[2], box[3])
        self._status(s, i)
        self.fig.canvas.draw_idle()

    def _status(self, s, i):
        run = os.path.basename(os.path.normpath(self.folder))
        if self.static is not None:
            mode = 'FINAL MAP'
        elif self.live:
            mode = 'RUN FINISHED' if self.tl.ended else 'LIVE'
        else:
            mode = 'REPLAY'
        self.title.set_text(mode)
        self.title.set_color('#c0392b' if mode == 'LIVE' else '#1d2b44')
        self.sub.set_text(run)
        lines = []
        if s.get('t') and self.static is None:
            el = s['t'] - self.tl.t0
            lines.append(f'time            {int(el // 60)}:{int(el % 60):02d}')
        n = s.get('wall', 0)
        if n is not None and n >= 0:
            lines.append(f'on wall         {n}  (counted from the start wall = 0)')
        cs = s.get('corners') or []
        lines.append(f'corners found   {len(cs)}' + ('   loop closed ✓' if s.get('closed') else ''))
        if s.get('pose') is not None:
            x, y = (s.get('live') or s['pose'])
            lines.append(f'position        x {x / 10:+.0f} cm, y {y / 10:+.0f} cm')
        if s.get('yaw') is not None:
            hd = (s['yaw'] + 180) % 360 - 180
            lines.append(f'heading         {hd:+.0f}°  (gyro; + = left of start)')
        npts = sum(len(w.get('pts') or []) for w in s['walls'].values())
        lines.append(f'wall contacts   {npts}')
        lines.append('')
        import textwrap
        lines += textwrap.wrap('now: ' + (s.get('doing') or ''), 44)
        self.status.set_text('\n'.join(lines))
        k = ['keys:  t tape map on/off   a auto-zoom   s save picture']
        if self.slider is not None:
            k.append('space play/pause   ←/→ step   ↑/↓ speed')
        k.append('The tape map is only for comparison: the robot never sees it.\n'
                 'It is placed with the measured start pose, so it lines up\n'
                 'only for runs started at that pose.' if self.truth else '')
        self.keys.set_text('\n'.join(k))

    # ----- interaction -----
    def on_timer(self):
        if self.live:
            if self.tl.read():
                self.redraw()
        elif self.playing and self.slider is not None:
            v = self.slider.val + self.speeds[self.speed_i] * POLL_MS / 1000
            if v >= self.slider.valmax:
                v = self.slider.valmax
                self.toggle_play()
            self.slider.set_val(v)

    def toggle_play(self):
        if self.slider is None:
            return
        self.playing = not self.playing
        if self.playing and self.slider.val >= self.slider.valmax - 0.5:
            self.slider.set_val(self.slider.valmin)
        self.bplay.label.set_text('pause' if self.playing else 'play')
        self.fig.canvas.draw_idle()

    def faster(self, d=1):
        self.speed_i = (self.speed_i + d) % len(self.speeds)
        self.bspeed.label.set_text(f'{self.speeds[self.speed_i]}x')
        self.fig.canvas.draw_idle()

    def step(self, d):
        if self.slider is None or not self.tl.states:
            return
        _, i = self.current()
        j = max(0, min(len(self.tl.states) - 1, i + d))
        if j == i and d > 0 and j + 1 < len(self.tl.states):
            j += 1
        self.slider.set_val(self.tl.states[j]['t'] - self.tl.t0 + 1e-3)

    def on_key(self, e):
        if e.key == 't':
            self.show_truth = not self.show_truth
            self._box = None
            self.redraw()
        elif e.key == 'a':
            self.auto = not self.auto
            self._box = None
            self.redraw()
        elif e.key == 's':
            out = os.path.join(self.folder, time.strftime('view_%H%M%S.png'))
            self.fig.savefig(out, dpi=130)
            print(f'saved {out}')
        elif e.key == ' ':
            self.toggle_play()
        elif e.key == 'right':
            self.step(+1)
        elif e.key == 'left':
            self.step(-1)
        elif e.key == 'up' and self.slider is not None:
            self.faster(+1)
        elif e.key == 'down' and self.slider is not None:
            self.faster(-1)


def newest_run(root='logs'):
    runs = [d for d in glob.glob(os.path.join(root, '*_20*')) if os.path.isdir(d)
            and (os.path.exists(os.path.join(d, VIEW_FILE)) or os.path.exists(os.path.join(d, 'frontend_map.json')))]
    return max(runs, key=os.path.getmtime) if runs else None


def main():
    ap = argparse.ArgumentParser(description='Live 2D view / replay of a wall-following run '
                                             '(what the robot thinks: its pose and its map).')
    ap.add_argument('run', nargs='?', help='run folder (default: the newest in logs/)')
    ap.add_argument('--live', action='store_true', help='follow a run in progress (the experiment starts this)')
    ap.add_argument('--png', help='save one picture instead of opening the window')
    ap.add_argument('--at', type=float, help='with --png: seconds into the run (default: the end)')
    a = ap.parse_args()
    run = a.run or newest_run()
    if not run or not os.path.isdir(run):
        sys.exit('no run folder (give one: python3 -m utils.live_view logs/<run>)')
    if not a.live and not a.png and not os.path.exists(os.path.join(run, VIEW_FILE)) \
            and not os.path.exists(os.path.join(run, 'frontend_map.json')):
        sys.exit(f'{run}: no view.jsonl or frontend_map.json to show')
    if a.live:   # wait for the recorder's header (the window may start first)
        for _ in range(50):
            if os.path.exists(os.path.join(run, VIEW_FILE)):
                break
            time.sleep(0.1)
    MapView(run, live=a.live, png=a.png, at=a.at)


if __name__ == '__main__':
    main()
