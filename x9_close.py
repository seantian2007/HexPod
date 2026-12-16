"""X9: map of one closed lap and its loop-closure correction (stage 8).

    python3 x9_close.py logs/x9map_<date>_<time>.json                    # raw + corrected map
    python3 x9_close.py logs/x9map_<date>_<time>.json --truth x9_course.json --png out.png

Map = the walls the robot followed, each with its direction (wall_yaw, gyro deg, CCW +) and the
wall points it touched (side / A/P / front / sweep contacts, mm, dead-reckoning frame).
  wall line  = that direction through the mean of its points (only the offset is fitted)
  corner     = intersection of two consecutive wall lines
  length L_i = distance between the corners at its two ends
  turn a_k   = wall_yaw(k+1) - wall_yaw(k)   (gyro turn + A/P residual; + = left / convex)
A closed lap (first corner reached again) gives the polygon of walls 1..n after the first corner.

Closure correction (walls need not be 90 deg): x = [L_1..L_n, a_1..a_n] with heading
theta_i = theta_1 + a_1 + ... + a_(i-1) (a_n is the turn back onto wall 1). A closed polygon needs
    c(x) = [ sum a_k - sign * 360,  sum L_i cos theta_i,  sum L_i sin theta_i ] = 0
(sum of the turns of any simple polygon is +-360). Minimise (x - x_hat)' W (x - x_hat), W = Sigma^-1,
Sigma = diag(sig_L_i^2, sig_a^2), sig_L_i^2 = (SIG_L_REL L_i)^2 + SIG_TURN^2, subject to c(x) = 0:
Gauss-Newton, delta = -Sigma J' (J Sigma J')^-1 c, J = dc/dx at the current x, 3 iterations.
"""
import argparse
import json
import math

SIG_L_REL = 0.05     # walk error after the slope scale, share of the wall length
SIG_TURN = 40.0      # mm: turn shift along the new wall (cannot be observed)
SIG_A = 4.0          # deg: corner angle error (X8: rms 3.1-4.6 deg)


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


def unit(deg):
    return math.cos(math.radians(deg)), math.sin(math.radians(deg))


def wall_line(w):
    """(direction deg, offset): points q with n.q = offset, n = left normal of the direction."""
    dx, dy = unit(w['yaw'])
    nx, ny = -dy, dx
    pts = w['pts']
    off = sum(nx * x + ny * y for x, y, *_ in pts) / len(pts)
    return w['yaw'], off


def intersect(l1, l2):
    """Intersection of two wall lines (None if almost parallel)."""
    (a1, o1), (a2, o2) = l1, l2
    d1, d2 = unit(a1), unit(a2)
    n1, n2 = (-d1[1], d1[0]), (-d2[1], d2[0])
    det = n1[0] * n2[1] - n1[1] * n2[0]
    if abs(det) < 0.05:                          # < ~3 deg apart: no corner to speak of
        return None
    return ((o1 * n2[1] - n1[1] * o2) / det, (n1[0] * o2 - o1 * n2[0]) / det)


def corners(walls):
    """Corner k = end of wall k (k = 0 .. len-2)."""
    lines = [wall_line(w) for w in walls]
    return [intersect(lines[k], lines[k + 1]) for k in range(len(walls) - 1)]


def lap_polygon(walls):
    """Walls 0..m from one run, where wall m is the first wall AFTER the closing corner (= wall 1
    again). Returns (L, a, theta1, c0): the closed polygon's n = m - 1 walls (wall 1 .. wall m-1),
    their turns (a_k = turn at the end of polygon wall k), wall 1's heading and corner 0 (start of
    wall 1)."""
    cs = corners(walls)
    m = len(walls) - 1
    L = [math.dist(cs[i - 1], cs[i]) for i in range(1, m)]               # walls 1 .. m-1
    a = [wrap(walls[i + 1]['yaw'] - walls[i]['yaw']) for i in range(1, m)]  # turn at the end of each
    return L, a, walls[1]['yaw'], cs[0]


DRIFT_MAX = 3.0      # deg/min: a bigger closure drift is not believed (no correction)


def _tmin_of(w, corners):
    """Minutes (any zero) at which wall w's direction was measured: w['yaw_t'] (Dec 15 front end), else the
    clock time of corner w['n'] (the turn onto it) from the map's corner list."""
    if w.get('yaw_t') is not None:
        return float(w['yaw_t'])
    for c in corners or []:
        if c.get('n') == w.get('n') and isinstance(c.get('t'), str):
            h, m, sec = (int(v) for v in c['t'].split(':'))
            return h * 60 + m + sec / 60.0
    return None


def drift_correct(walls, corners=None):
    """Sean, Dec 15: back on wall 1 after a lap the true turn is exactly +-360 deg, so the gyro's turn
    minus 360, divided by the time between the two measurements of wall 1, is the gyro drift rate.
    Every wall direction is then corrected by rate * (its time - wall 1's time). No calibration
    before the run. Walls 0..m as in lap_polygon (wall m = wall 1 again). Returns (walls, rate) with
    rate None (walls unchanged) when times are missing or the rate is not believable."""
    m = len(walls) - 1
    if m < 3:
        return walls, None
    t = [_tmin_of(w, corners) for w in walls]
    if t[1] is None or t[m] is None or any(v is None for v in t[1:m + 1]):
        return walls, None
    for i in range(2, m + 1):                 # a run across midnight
        while t[i] < t[i - 1] - 600:
            t[i] += 1440
    a = [wrap(walls[i + 1]['yaw'] - walls[i]['yaw']) for i in range(1, m)]
    total = sum(a)
    sign = 1.0 if total > 0 else -1.0
    span = t[m] - t[1]
    if span <= 1.0:
        return walls, None
    rate = (total - sign * 360.0) / span
    if abs(rate) > DRIFT_MAX:
        return walls, None
    t0 = t[0] if t[0] is not None else t[1]
    out = []
    for i, w in enumerate(walls):
        ti = t[i] if t[i] is not None else t0
        out.append(dict(w, yaw=w['yaw'] - rate * (ti - t[1])))
    return out, rate


def headings(theta1, a):
    th = [theta1]
    for k in range(len(a) - 1):
        th.append(th[-1] + a[k])
    return th


def residual(L, a, theta1, sign):
    th = headings(theta1, a)
    return [sum(a) - sign * 360.0,
            sum(l * math.cos(math.radians(t)) for l, t in zip(L, th)),
            sum(l * math.sin(math.radians(t)) for l, t in zip(L, th))]


def close_loop(L, a, theta1, sign=None, sig_l_rel=SIG_L_REL, sig_turn=SIG_TURN, sig_a=SIG_A, iters=3):
    """Weighted least-squares closure. Returns dict(L, a, r0 (residual before), r (after))."""
    import numpy as np
    n = len(L)
    if sign is None:
        sign = 1.0 if sum(a) > 0 else -1.0
    x_hat = np.array(list(L) + list(a), float)
    var = np.array([(sig_l_rel * l) ** 2 + sig_turn ** 2 for l in L] + [sig_a ** 2] * n)
    S = np.diag(var)
    x = x_hat.copy()
    r0 = residual(L, a, theta1, sign)
    for _ in range(iters):
        Lc, ac = x[:n], x[n:]
        th = np.radians(headings(theta1, list(ac)))
        J = np.zeros((3, 2 * n))
        J[0, n:] = 1.0
        J[1, :n], J[2, :n] = np.cos(th), np.sin(th)
        # d(heading_i)/d(a_k) = 1 for k < i  (in rad per deg)
        for k in range(n):
            dth = np.array([1.0 if i > k else 0.0 for i in range(n)]) * math.pi / 180
            J[1, n + k] = -(Lc * np.sin(th) * dth).sum()
            J[2, n + k] = (Lc * np.cos(th) * dth).sum()
        # linearise around x, keep the step relative to x_hat (proper constrained GN)
        c = np.array(residual(list(Lc), list(ac), theta1, sign)) + J @ (x_hat - x)
        x = x_hat - S @ J.T @ np.linalg.solve(J @ S @ J.T, c)
    return dict(L=list(x[:n]), a=list(x[n:]), r0=r0, r=residual(list(x[:n]), list(x[n:]), theta1, sign),
                sign=sign)


def polygon_points(c0, theta1, L, a):
    pts = [tuple(c0)]
    for l, t in zip(L, headings(theta1, a)):
        dx, dy = unit(t)
        pts.append((pts[-1][0] + l * dx, pts[-1][1] + l * dy))
    return pts


def truth_polygon(truth):
    """truth json: walls (cm, from the START wall), turns (deg, + = RIGHT, at the end of each wall).
    Rotated so it starts with the wall after the first corner, like lap_polygon. Returns (L mm, a deg
    CCW +, names)."""
    L = [10.0 * v for v in truth['walls']]
    a = [-v for v in truth['turns']]
    names = truth.get('names') or [chr(65 + i) for i in range(len(L))]
    return L[1:] + L[:1], a[1:] + a[:1], names[1:] + names[:1]


def compare(L, a, tL, ta):
    dl = [100.0 * (x - t) / t for x, t in zip(L, tL)]
    da = [x - t for x, t in zip(a, ta)]
    rms = lambda v: math.sqrt(sum(x * x for x in v) / len(v))
    return dict(len_err_pct=dl, turn_err=da, len_rms_pct=rms(dl), turn_rms=rms(da))


def corner_errors(pts, tpts):
    """Corner position errors (mm) after aligning both polygons at corner 0 and wall 1's direction."""
    def frame(P):
        (x0, y0), (x1, y1) = P[0], P[1]
        ang = math.atan2(y1 - y0, x1 - x0)
        c, s = math.cos(-ang), math.sin(-ang)
        return [((x - x0) * c - (y - y0) * s, (x - x0) * s + (y - y0) * c) for x, y in P]
    A, B = frame(pts), frame(tpts)
    return [math.dist(p, q) for p, q in zip(A, B)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map')
    ap.add_argument('--truth', help='json with walls (cm) and turns (deg, + = right) from the start wall')
    ap.add_argument('--png')
    a = ap.parse_args()
    m = json.load(open(a.map))
    walls = m['walls']
    if not m.get('closed'):
        print('lap not closed: no correction, raw walls only')
    L, t, th1, c0 = lap_polygon(walls)
    res = close_loop(L, t, th1)
    n = len(L)
    print(f'{n} walls, sum of turns {sum(t):+.1f} deg -> {"ROOM" if res["sign"] < 0 else "ISLAND"}')
    r0 = res['r0']
    per = sum(L)
    print(f'closure residual before: angle {r0[0]:+.1f} deg, position {math.hypot(r0[1], r0[2]):.0f} mm '
          f'({100 * math.hypot(r0[1], r0[2]) / per:.1f}% of {per:.0f} mm)')
    tr = None
    if a.truth:
        tr = json.load(open(a.truth))
        tL, ta, names = truth_polygon(tr)
    else:
        names = [str(i + 1) for i in range(n)]
    print(f"{'wall':>5} {'L raw':>7} {'L corr':>7} {'turn raw':>8} {'corr':>7}" + ('  truth L / turn' if tr else ''))
    for i in range(n):
        s = f'{names[i]:>5} {L[i]:7.0f} {res["L"][i]:7.0f} {t[i]:+8.1f} {res["a"][i]:+7.1f}'
        if tr:
            s += f'  {tL[i]:6.0f} / {ta[i]:+6.1f}'
        print(s)
    if tr:
        for lab, LL, aa in (('raw', L, t), ('corrected', res['L'], res['a'])):
            c = compare(LL, aa, tL, ta)
            ce = corner_errors(polygon_points(c0, th1, LL, aa)[:-1], polygon_points((0, 0), 0, tL, ta)[:-1])
            print(f'{lab:>10}: wall length rms {c["len_rms_pct"]:.1f}%, turn rms {c["turn_rms"]:.1f} deg, '
                  f'corner rms {math.sqrt(sum(e * e for e in ce) / len(ce)) / 10:.1f} cm')
    if a.png:
        plot(a.png, c0, th1, L, t, res, (tL, ta) if tr else None, names)


def plot(path, c0, th1, L, t, res, truth, names):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    def framed(P):
        (x0, y0), (x1, y1) = P[0], P[1]
        ang = math.atan2(y1 - y0, x1 - x0)
        c, s = math.cos(-ang), math.sin(-ang)
        return [(((x - x0) * c - (y - y0) * s) / 10, ((x - x0) * s + (y - y0) * c) / 10) for x, y in P]

    fig, ax = plt.subplots(figsize=(7, 7), dpi=150)
    raw = framed(polygon_points(c0, th1, L, t))
    cor = framed(polygon_points(c0, th1, res['L'], res['a']))
    if truth:
        tru = framed(polygon_points((0, 0), 0, *truth))
        ax.plot(*zip(*tru), color='#333', lw=3, label='truth (tape)')
    ax.plot(*zip(*raw), '--', color='#f47230', lw=1.8, label='raw (dead reckoning + probes)')
    ax.plot(*zip(*cor), color='#257de0', lw=1.8, label='after loop closure')
    for i, (x, y) in enumerate(cor[:-1]):
        ax.text(x, y, f' c{i}', fontsize=8, color='#257de0')
    ax.set_aspect('equal')
    ax.grid(alpha=.25)
    ax.set_xlabel('cm (x = along the first wall after corner 0)')
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path)


if __name__ == '__main__':
    main()
