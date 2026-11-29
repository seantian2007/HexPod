"""X8 figures (run from py/x8/):  python3 figs.py [names...]"""
import math
import os
import sys

import numpy as np
import pandas as pd
from matplotlib.lines import Line2D
from matplotlib.patches import FancyBboxPatch, Polygon, Rectangle, Circle, FancyArrowPatch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from style import *  # noqa: E402,F401,F403
import data as D  # noqa: E402

RUNCOL = {'20261127_171709': C5, '20261127_231754': C7, '20261128_161113': C4,
          '20261128_163441': C1, '20261128_220025': C2}
WALLCOL = {'A': C3, 'B': C1, 'C': C2, 'D': C7, 'E': C4}
SOLID = '#e4e4e4'
WALLC = '#4a4a4a'


def short(run):
    return run[4:6] + '-' + run[6:8] + ' ' + run[9:11] + ':' + run[11:13]


# ---------------------------------------------------------------- robot glyph
def body_pts(c, phi, pts):
    f = np.array([math.cos(phi), math.sin(phi)])
    l = np.array([-math.sin(phi), math.cos(phi)])
    return [tuple(np.array(c) + x * f + y * l) for x, y in pts]


def draw_robot(ax, c, phi_deg, s=1.0, toes=True, circle=False, lw=0.8, z=5, hide=()):
    """Macaroon top view: hexagon body r 98.4, toes at 260.4 mm (units scaled by s)."""
    phi = math.radians(phi_deg)
    R, T = 98.4 * s, 260.4 * s
    ang = np.radians([30, 90, 150, 210, 270, 330])
    hexp = body_pts(c, phi, [(R * math.cos(a), R * math.sin(a)) for a in ang])
    ax.add_patch(Polygon(hexp, closed=True, fc='#f4f4f4', ec=DARK, lw=lw, zorder=z))
    nose = body_pts(c, phi, [(R * 0.75, 0)])[0]
    ax.add_patch(Polygon(body_pts(c, phi, [(R * 0.9, 0), (R * 0.45, R * 0.22), (R * 0.45, -R * 0.22)]),
                         closed=True, fc=DARK, ec='none', zorder=z + 1))
    toe_xy = {}
    names = ['L1', 'L2', 'L3', 'R3', 'R2', 'R1']
    if toes:
        for a, nm in zip(ang, names):
            p0 = body_pts(c, phi, [(R * math.cos(a), R * math.sin(a))])[0]
            p1 = body_pts(c, phi, [(T * math.cos(a), T * math.sin(a))])[0]
            toe_xy[nm] = p1
            if nm in hide:
                continue
            ax.plot(*zip(p0, p1), color='#a9a9a9', lw=lw * 1.2, zorder=z - 1, solid_capstyle='round')
            ax.scatter(*p1, s=6 * lw, color='#a9a9a9', zorder=z)
    if circle:
        ax.add_patch(Circle(c, T, fc='none', ec='#b9b9b9', lw=0.6, ls=(0, (2, 2)), zorder=z - 2))
    return toe_xy, nose


# ---------------------------------------------------------------- Fig 1: course
def fig_course():
    fig, ax = plt.subplots(figsize=(7.0, 3.6))
    ax.set_aspect('equal')
    ax.grid(False)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.set_xticks([])
    ax.set_yticks([])
    B, Cc, Dd = 117.0, 71.0, 59.0
    # solid material
    ax.add_patch(Rectangle((-7, -112), 7, 112 + 7, fc=SOLID, ec='none'))
    ax.add_patch(Rectangle((-7, 0), B + Dd + 40, 7, fc=SOLID, ec='none'))
    ax.add_patch(Rectangle((B, -Cc), Dd, Cc, fc=SOLID, ec='none'))
    lw = 2.4
    ax.plot([0, 0], [-112, 0], color=WALLC, lw=lw, solid_capstyle='butt')
    ax.plot([0, B], [0, 0], color=WALLC, lw=lw, solid_capstyle='butt')
    ax.plot([B, B], [0, -Cc], color=WALLC, lw=lw, solid_capstyle='butt')
    ax.plot([B, B + Dd], [-Cc, -Cc], color=WALLC, lw=lw, solid_capstyle='butt')
    ax.plot([B + Dd, B + Dd], [-Cc, -22], color=WALLC, lw=lw, solid_capstyle='butt')
    ax.plot([B + Dd, B + Dd], [-22, 0], color=WALLC, lw=1.0, ls=(0, (3, 2)))
    # wall labels
    kw = dict(fontsize=8.5, color=DARK, fontweight='bold')
    ax.text(-10, -55, 'A  (start wall)', rotation=90, ha='right', va='center', **kw)
    ax.text(B / 2, 9, 'B   117 cm', ha='center', va='bottom', **kw)
    ax.text(B + 3, -Cc / 2, 'C\n71 cm', ha='left', va='center', **kw)
    ax.text(B + Dd / 2, -Cc - 3, 'D   59 cm', ha='center', va='top', **kw)
    ax.text(B + Dd + 3, -46, 'E', ha='left', va='center', **kw)
    ax.text(B + Dd / 2, -Cc / 2 + 6, 'box', ha='center', va='center', fontsize=8, color=GRAY, style='italic')
    # nominal body-centre path: 28.5 cm from every wall (toe circle 26.0 + gap 2.5)
    o = 28.5
    y0 = -70
    path = [(o, y0), (o, -o), (B - o, -o), (B - o, -Cc - o), (B + Dd + o, -Cc - o), (B + Dd + o, -38)]
    xs, ys = zip(*path)
    ax.plot(xs, ys, color=C1, lw=1.1, ls=(0, (4, 2)), zorder=3)
    for (xa, ya), (xb, yb) in zip(path, path[1:]):
        xm, ym = (xa + xb) / 2, (ya + yb) / 2
        dx, dy = (xb - xa), (yb - ya)
        n = math.hypot(dx, dy)
        ax.annotate('', xy=(xm + 3 * dx / n, ym + 3 * dy / n), xytext=(xm - 3 * dx / n, ym - 3 * dy / n),
                    arrowprops=dict(arrowstyle='-|>', color=C1, lw=1.0, mutation_scale=9), zorder=4)
    # corners
    ck = dict(s=26, color='white', edgecolor=DARK, linewidths=1.0, zorder=6)
    for (x, y) in [(0, 0), (B, 0), (B, -Cc), (B + Dd, -Cc)]:
        ax.scatter(x, y, **ck)
    tk = dict(fontsize=7.6, color=DARK)
    ax.text(3, -3, '1  concave', ha='left', va='top', **tk)
    ax.text(B - 3, -3, '2  concave', ha='right', va='top', **tk)
    ax.text(B - 3, -Cc - 3, '3  convex', ha='right', va='top', **tk)
    ax.text(B + Dd + 3, -Cc - 3, '4  convex', ha='left', va='top', **tk)
    # robot to scale at the start
    s = 0.1   # mm -> cm
    _, _ = draw_robot(ax, (o, y0), 90, s=s, circle=True, lw=0.7, z=7)
    ax.text(2, y0 - 29, 'start: robot (to scale) parallel to A,\nL2 toe ≈ 25 mm from the wall;\ndotted = toe circle r = 260 mm',
            fontsize=7, ha='left', va='top', color=DARK)
    ax.text(o + 3, -o - 3, 'body-centre path,\n≈ 285 mm from the wall', fontsize=7, color=C1, ha='left', va='top')
    ax.set_xlim(-22, B + Dd + o + 8)
    ax.set_ylim(-Cc - o - 18, 14)
    # scale bar
    ax.plot([B + Dd + 2, B + Dd + 22], [8, 8], color=DARK, lw=1.2)
    ax.text(B + Dd + 12, 9.5, '20 cm', ha='center', va='bottom', fontsize=7)
    save(fig, 'x8_fig1_course.png')


# ---------------------------------------------------------------- Fig 2: algorithm
def fig_algorithm():
    W, H = 7.3, 7.75
    fig = plt.figure(figsize=(W, H))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.axis('off')
    FS = 7.6
    EC = '#444444'

    def box(cx, cy, w, h, text, fc='white', ec=EC, lw=0.8, fs=FS, ha='center', pad=0.07, rs=0.06, bold=False):
        ax.add_patch(FancyBboxPatch((cx - w / 2, cy - h / 2), w, h, boxstyle=f'round,pad=0,rounding_size={rs}',
                                    fc=fc, ec=ec, lw=lw, zorder=2))
        x = cx if ha == 'center' else cx - w / 2 + pad
        ax.text(x, cy, text, ha=ha, va='center', fontsize=fs, zorder=3, linespacing=1.35,
                fontweight='bold' if bold else 'normal')

    def diamond(cx, cy, w, h, text):
        ax.add_patch(Polygon([(cx, cy + h / 2), (cx + w / 2, cy), (cx, cy - h / 2), (cx - w / 2, cy)],
                             closed=True, fc='#fff7e0', ec='#b8860b', lw=0.8, zorder=2))
        ax.text(cx, cy, text, ha='center', va='center', fontsize=FS, zorder=3, linespacing=1.25)

    def arrow(p0, p1, color=EC, label=None, lpos=None, lha='left', lcol=None):
        ax.annotate('', xy=p1, xytext=p0, arrowprops=dict(arrowstyle='-|>', color=color, lw=0.9,
                                                          mutation_scale=8, shrinkA=0, shrinkB=0), zorder=1)
        if label:
            ax.text(*lpos, label, fontsize=FS - 0.4, ha=lha, va='center', color=lcol or color, fontweight='bold')

    def poly(pts, color=EC):
        xs, ys = zip(*pts)
        ax.plot(xs[:-1], ys[:-1], color=color, lw=0.9, zorder=1)
        arrow(pts[-2], pts[-1], color=color)

    cx, bw = 2.05, 3.7
    ax.text(0.08, H - 0.12, 'Main loop  (wall on the left; one step = 50 mm)', fontsize=8.6, fontweight='bold',
            va='top')
    y = dict(S=7.18, P1=6.55, P2=5.83, D2=5.2, P3=4.55, D3=3.85, P4=3.12, P5=2.5)
    box(cx, y['S'], 3.15, 0.3, 'start: robot parallel to the wall, L2 toe ≈ 25 mm away', fc='#eef4fc', rs=0.15)
    box(cx, y['P1'], bw, 0.56, '①  Align, only at the start, after a corner, or on a gap trend\n'
        '     (> 0.15 mm/mm twice): A/P → turn parallel → wall_yaw ← gyro\n     yaw → strafe until the side gap is 25 mm',
        ha='left')
    box(cx, y['P2'], bw, 0.42, '②  Front probe: L1 forward, sees ≤ ~55 mm ahead;\n     a contact is confirmed by a second, slow probe',
        ha='left')
    diamond(cx, y['D2'], 1.5, 0.48, 'wall ahead?')
    box(cx, y['P3'], bw, 0.42, '③  Side probe (L2): every 2nd step,\n     every step while the gap is > 35 mm', ha='left')
    diamond(cx, y['D3'], 2.05, 0.62, 'contact, and the gap\ngrew ≤ 30 mm?')
    box(cx, y['P4'], bw, 0.56, '④  Adapt the slip feed-forward: drift += 0.6 · slip (6–30°)\n'
        '     If the gap is outside 15–40 mm: strafe 0.7 × error\n     (20–40 mm per try, ≤ 3 tries, re-probe each time)', ha='left')
    box(cx, y['P5'], bw, 0.42, '⑤  Walk 50 mm: gyro holds wall_yaw;\n     lateral feed-forward  v_lat = −tan(drift) · v_fwd',
        fc='#eef4fc', ha='left')
    # vertical arrows
    seq = [('S', 0.15, 'P1', 0.28), ('P1', 0.28, 'P2', 0.21), ('P2', 0.21, 'D2', 0.24), ('D2', 0.24, 'P3', 0.21),
           ('P3', 0.21, 'D3', 0.31), ('D3', 0.31, 'P4', 0.28), ('P4', 0.28, 'P5', 0.21)]
    for a, ha_, b, hb in seq:
        arrow((cx, y[a] - ha_), (cx, y[b] + hb))
    ax.text(cx + 0.06, (y['D2'] - 0.24 + y['P3'] + 0.21) / 2, 'no', fontsize=FS - 0.4, fontweight='bold',
            va='center', color=EC)
    ax.text(cx + 0.06, (y['D3'] - 0.31 + y['P4'] + 0.28) / 2, 'yes', fontsize=FS - 0.4, fontweight='bold',
            va='center', color=EC)
    # loop back
    xl = cx - bw / 2 - 0.12
    poly([(cx - bw / 2, y['P5']), (xl, y['P5']), (xl, y['P1']), (cx - bw / 2, y['P1'])])
    ax.text(xl - 0.04, (y['P5'] + y['P1']) / 2, 'next step', rotation=90, fontsize=FS - 0.6, ha='right',
            va='center', color=GRAY)
    # branches
    bx = 4.25
    xr = cx + 0.75
    arrow((xr, y['D2']), (bx + 0.05, y['D2']), color=C8, label='yes', lpos=(xr + 0.08, y['D2'] + 0.1), lcol=C8)
    box(bx + 0.95, y['D2'], 1.9, 0.32, 'CONCAVE corner  →  (a)', fc='#fdecec', ec=C8, bold=True, rs=0.15)
    xr = cx + 1.025
    arrow((xr, y['D3']), (bx + 0.05, y['D3']), color='#b8860b', label='no', lpos=(xr + 0.08, y['D3'] + 0.1),
          lcol='#b8860b')
    box(bx + 1.5, y['D3'], 2.9, 0.78, 'Did the wall end?\n'
        '•  last gap ≤ 60 mm  →  yes\n'
        '•  last gap > 60 mm  →  strafe in once and probe\n    again; still no contact → yes',
        ha='left', ec='#b8860b', fc='#fffaf0')
    arrow((bx + 1.5, y['D3'] - 0.39), (bx + 1.5, y['P4'] + 0.16), color=C6, label='yes',
          lpos=(bx + 1.56, (y['D3'] - 0.39 + y['P4'] + 0.16) / 2), lcol=C6)
    box(bx + 1.5, y['P4'], 1.9, 0.32, 'CONVEX corner  →  (b)', fc='#e9f6ec', ec=C6, bold=True, rs=0.15)
    poly([(bx + 0.05, y['D3'] - 0.25), (bx - 0.25, y['D3'] - 0.25), (bx - 0.25, y['P4'] + 0.12),
          (cx + bw / 2, y['P4'] + 0.12)], color='#b8860b')
    ax.text(bx - 0.21, y['D3'] - 0.42, 'no: keep\nfollowing', fontsize=FS - 1.0, color='#b8860b', ha='left',
            va='top')

    # corner procedures
    top = 2.07
    hgt = 1.8
    for x0, wd, col, fc, title, lines in [
        (0.08, 3.5, C8, '#fdf3f3', '(a)  CONCAVE corner: wall ahead',
         ['1  back up until the body centre is ≥ 290 mm from the front',
          '    wall (the toes sweep a 260 mm circle when turning)',
          '2  turn −90° on the gyro (closed loop, tolerance 2°)',
          '3  A/P on the new wall:',
          '    corner angle = gyro turn + A/P residual',
          '4  turn by the residual if > 2°; wall_yaw ← gyro yaw;',
          '    strafe to gap 25 mm; back to ②']),
        (3.68, 3.54, C6, '#f2faf4', '(b)  CONVEX corner: wall ended on the left',
         ['1  sweep S: L2 reaches past the old wall line and moves',
          '    backward until it touches the wall end → p = how far',
          '    the body centre already is past the end',
          '2  walk 285 − p mm; turn +90° on the gyro; walk 380 mm',
          '    (the new wall starts ≈ 285 mm ahead of the body)',
          '3  strafe left 40 mm per try until L2 touches (≤ 250 mm)',
          '4  A/P → corner angle = gyro turn + residual; as (a) 4']),
    ]:
        ax.add_patch(FancyBboxPatch((x0, top - hgt), wd, hgt, boxstyle='round,pad=0,rounding_size=0.06',
                                    fc=fc, ec=col, lw=1.0, zorder=1))
        ax.text(x0 + 0.1, top - 0.12, title, fontsize=8.2, fontweight='bold', color=col, va='top')
        ax.text(x0 + 0.1, top - 0.42, '\n'.join(lines), fontsize=FS - 0.2, va='top', linespacing=1.45)
    ax.text(W - 0.08, 0.04, 'every walk/strafe holds wall_yaw on the gyro; every probe is made standing still',
            fontsize=FS - 0.8, color=GRAY, ha='right', va='bottom')
    save(fig, 'x8_fig2_algorithm.png')


# ---------------------------------------------------------------- Fig 3: F and S probes
def fig_probes():
    fig, axs = plt.subplots(2, 2, figsize=(6.8, 5.6), gridspec_kw=dict(width_ratios=[1.0, 1.05], wspace=0.28,
                                                                        hspace=0.36))
    # ---- (a) front probe geometry
    ax = axs[0, 0]
    ax.set_aspect('equal')
    ax.axis('off')
    gF = 40.0
    yF = 225.5 + gF
    ax.add_patch(Rectangle((-330, yF), 650, 28, fc=SOLID, ec='none'))
    ax.plot([-330, 320], [yF, yF], color=WALLC, lw=1.6)
    ax.add_patch(Rectangle((-313, -290), 28, 290 + yF, fc=SOLID, ec='none'))
    ax.plot([-285, -285], [-290, yF], color=WALLC, lw=1.6)
    toes, _ = draw_robot(ax, (0, 0), 90, s=1.0, lw=0.7, hide=('L1', 'L2', 'L3', 'R3', 'R2', 'R1'), circle=True)
    l1c = body_pts((0, 0), math.pi / 2, [(98.4 * math.cos(math.radians(30)), 98.4 * math.sin(math.radians(30)))])[0]
    t1 = toes['L1']
    ax.plot(*zip(l1c, t1), color=C1, lw=1.3, zorder=4)
    ax.scatter(*t1, s=14, color=C1, zorder=6)
    ax.annotate('', xy=(t1[0], yF - 1), xytext=t1, arrowprops=dict(arrowstyle='-|>', color=C1, lw=1.1,
                                                                   mutation_scale=8, shrinkA=2, shrinkB=0), zorder=6)
    ax.text(t1[0] + 12, (t1[1] + yF) / 2, r'$g_F$', color=C1, fontsize=9, va='center', ha='left')
    ax.text(t1[0] + 60, t1[1] - 30, 'L1 toe: 225 mm ahead\nof the body centre', color=C1, fontsize=6.8,
            ha='left', va='top')
    ax.text(310, yF + 14, 'wall ahead', fontsize=7, ha='right', va='center', color=DARK)
    ax.text(-299, -170, 'side wall', fontsize=7, rotation=90, ha='center', va='center', color=DARK)
    ax.set_xlim(-330, 330)
    ax.set_ylim(-285, yF + 34)
    ax.set_title('front probe F: L1 moves along +x', loc='left', fontsize=8.5)
    panel(ax, 'a', x=-0.13, y=1.03)

    # ---- (b) front probe calibration
    ax = axs[0, 1]
    pf = pd.concat([pd.read_csv(os.path.join(LOGS, f)) for f in ('probe_20261127_165018.csv', 'probe_20261127_165353.csv')])
    hit = pf[pf.contact == 1]
    miss = pf[pf.contact == 0]
    x = hit.true_gap.values
    yv = hit.ext.values
    res = yv - (x + 27.0)
    xx = np.array([0, 90])
    ax.plot(xx, xx + 27, color=GRAY, lw=1.0, ls=(0, (4, 2)), label='ext = gap + 27 (used)')
    ax.scatter(x, yv, s=18, color=C1, zorder=3, label='contact (3 per gap)')
    ax.scatter(miss.true_gap, miss.ext, s=24, marker='x', color=C8, zorder=3, label='no contact (max ext 95)')
    ax.axhline(95, color=C8, lw=0.6, ls=':')
    ax.set_xlabel('true distance to the wall ahead (mm)')
    ax.set_ylabel('contact ext (mm)')
    ax.set_xlim(-5, 95)
    ax.set_ylim(15, 105)
    ax.legend(loc='upper left', handlelength=1.6)
    ax.text(93, 22, f'residual σ {res.std(ddof=1):.1f} mm, max |r| {np.abs(res).max():.1f} mm\n'
                    f'usable range ≈ 0–60 mm', ha='right', va='bottom', fontsize=7)
    ax.set_title('F calibration (4 distances × 3)', loc='left', fontsize=8.5)
    panel(ax, 'b', x=-0.16, y=1.03)
    print('F residual', res.round(1), 'sd', res.std(ddof=1).round(2), 'LSQ', np.polyfit(x, yv, 1).round(3))

    # ---- (c) sweep geometry
    ax = axs[1, 0]
    ax.set_aspect('equal')
    ax.axis('off')
    yend = -60.0
    ax.add_patch(Rectangle((-330, -290), 45, 290 + yend, fc=SOLID, ec='none'))
    ax.plot([-285, -285], [-290, yend], color=WALLC, lw=1.6)
    ax.plot([-330, -285], [yend, yend], color=WALLC, lw=1.6)
    ax.plot([-285, -285], [yend, 230], color=GRAY, lw=0.7, ls=(0, (3, 2)))
    ax.text(-290, 200, 'old wall line', fontsize=6.6, color=GRAY, ha='right', va='top', rotation=90)
    toes, _ = draw_robot(ax, (0, 0), 90, s=1.0, lw=0.7, hide=('L1', 'L2', 'L3', 'R3', 'R2', 'R1'), circle=True)
    l2c = (-98.4, 0)
    p0 = (-260.4, 0)
    p1 = (-260.4, 20)
    p2 = (-312, 20)
    hitp = (-312, yend)
    ax.plot(*zip(l2c, p0), color=C2, lw=1.3, zorder=4)
    ax.plot(*zip(p0, p1, p2), color=C2, lw=0.9, ls=(0, (2, 1.5)), zorder=4)
    ax.annotate('', xy=(hitp[0], hitp[1] + 1), xytext=p2, arrowprops=dict(arrowstyle='-|>', color=C2, lw=1.1,
                                                                         mutation_scale=8, shrinkA=0, shrinkB=0),
                zorder=6)
    ax.scatter(*p0, s=12, color=C2, zorder=6)
    ax.scatter(*hitp, s=16, color=C8, zorder=6)
    ax.text(-270, 95, '① toe to x = +20 mm and out\n    past the old wall line', fontsize=6.6, color=C2,
            ha='left', va='bottom')
    ax.text(-270, -95, '② sweep backward until it\n    touches the end face', fontsize=6.6, color=C2, ha='left',
            va='top')
    xd = 200
    ax.plot([-285, xd + 10], [yend, yend], color=GRAY, lw=0.5, ls=':')
    ax.plot([0, xd + 10], [0, 0], color=GRAY, lw=0.5, ls=':')
    ax.text(xd + 8, 6, 'body centre', fontsize=6.4, color=GRAY, va='bottom')
    ax.annotate('', xy=(xd, yend), xytext=(xd, 0), arrowprops=dict(arrowstyle='<->', color=DARK, lw=0.8,
                                                                    mutation_scale=7, shrinkA=0, shrinkB=0))
    ax.text(xd + 8, yend / 2, 'p', fontsize=9, ha='left', va='center')
    ax.text(xd + 8, yend - 6, 'wall end', fontsize=6.4, color=GRAY, va='top')
    ax.text(-307, -180, 'wall that ends', fontsize=7, rotation=90, ha='center', va='center', color=DARK)
    ax.set_xlim(-330, 330)
    ax.set_ylim(-285, 235)
    ax.set_title('sweep S at a wall end (leg L2)', loc='left', fontsize=8.5)
    panel(ax, 'c', x=-0.13, y=1.03)

    # ---- (d) sweep calibration
    ax = axs[1, 1]
    ps = pd.read_csv(os.path.join(LOGS, 'probe_20261128_155148.csv'))
    xt = ps.true_gap.values
    ye = ps.ext.values
    xx = np.array([-5, 80])
    ax.plot(xx, xx, color=LIGHT.replace('e9', 'bb'), lw=0.9, label='ext = distance')
    ax.plot(xx, xx + 9.5, color=GRAY, lw=1.0, ls=(0, (4, 2)), label='ext = distance + 9.5 (used)')
    ax.scatter(xt, ye, s=20, color=C2, zorder=3, label='measurement')
    for a, b in zip(xt, ye):
        ax.text(a + 2, b - 1.5, f'+{b - a:.0f}', fontsize=6.8, color=C2, va='top')
    ax.set_xlabel('wall end behind the sweep start (mm)')
    ax.set_ylabel('sweep ext at contact (mm)')
    ax.set_xlim(-5, 80)
    ax.set_ylim(-5, 90)
    ax.legend(loc='upper left', handlelength=1.6)
    ax.text(78, 2, 'p = ext − 20 − 9.5 mm\n(sweep starts at x = +20 mm)', ha='right', va='bottom', fontsize=7)
    ax.set_title('S calibration (4 positions)', loc='left', fontsize=8.5)
    panel(ax, 'd', x=-0.16, y=1.03)
    save(fig, 'x8_fig3_probes.png')


# ---------------------------------------------------------------- Fig 4: maps
def fig_maps():
    F = D.fits()
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 2.6), gridspec_kw=dict(wspace=0.08))
    fig.subplots_adjust(bottom=0.2)
    for ax, run, letter in zip(axs, D.SUCCESS, 'ab'):
        r = F[f'{run}_0.955']
        ax.set_aspect('equal')
        Tc = np.array(r['truth_corners']) / 10
        B = Tc[1][0]
        Ec = np.array(r['corners']) / 10
        # solid material (truth)
        ax.add_patch(Rectangle((-8, -95), 8, 95 + 8, fc=SOLID, ec='none', zorder=0))
        ax.add_patch(Rectangle((-8, 0), 215, 8, fc=SOLID, ec='none', zorder=0))
        ax.add_patch(Rectangle((B, -71), 59, 71, fc=SOLID, ec='none', zorder=0))
        tw = [[(0, -95), (0, 0)], [(0, 0), (B, 0)], [(B, 0), (B, -71)], [(B, -71), (B + 59, -71)],
              [(B + 59, -71), (B + 59, -20)]]
        for k, seg in enumerate(tw):
            (xa, ya), (xb, yb) = seg
            ax.plot([xa, xb], [ya, yb], color='#9a9a9a', lw=3.2, solid_capstyle='butt', zorder=1,
                    ls='-' if k < 4 else (0, (2, 1)))
        # path
        P = np.array([q[0] for q in r['pose']]) / 10
        ax.plot(P[:, 0], P[:, 1], color=C1, lw=0.6, alpha=0.55, zorder=2)
        ax.scatter(P[0, 0], P[0, 1], s=18, color=C1, zorder=4)
        # fitted lines
        L = {k: (np.array(v[0]) / 10, np.array(v[1])) for k, v in r['lines'].items()}
        pts = {k: np.array(v) / 10 for k, v in r['pts'].items()}

        def proj(k, p):
            c, u = L[k]
            return float((p - c) @ u)

        def at(k, t):
            c, u = L[k]
            return c + t * u
        segs = {'A': (min(proj('A', p) for p in pts['A']), proj('A', Ec[0])),
                'B': (proj('B', Ec[0]), proj('B', Ec[1])), 'C': (proj('C', Ec[1]), proj('C', Ec[2])),
                'D': (proj('D', Ec[2]), proj('D', Ec[3])),
                'E': (proj('E', Ec[3]), max(proj('E', p) for p in pts['E']))}
        for k, (t0, t1) in segs.items():
            a, b = at(k, t0), at(k, t1)
            ax.plot([a[0], b[0]], [a[1], b[1]], color=DARK, lw=1.3, zorder=3)
        for k, v in pts.items():
            ax.scatter(v[:, 0], v[:, 1], s=7, color=WALLCOL[k], zorder=5, lw=0)
        Fp = np.array(r['F']) / 10
        ax.scatter(Fp[:, 0], Fp[:, 1], s=20, marker='^', color=DARK, zorder=5, lw=0)
        for i in range(4):
            ax.scatter(*Tc[i], s=26, facecolor='white', edgecolor='#7a7a7a', lw=1.0, zorder=6)
            ax.scatter(*Ec[i], s=16, color=DARK, zorder=7)
            if i > 0:
                ax.annotate('', xy=Ec[i], xytext=Tc[i], arrowprops=dict(arrowstyle='-|>', color=C8, lw=0.8,
                                                                         mutation_scale=7, shrinkA=3, shrinkB=2),
                            zorder=6)
        offs = [(3, 3, 'left', 'bottom'), (-2, 4, 'right', 'bottom'), (-3, -3, 'right', 'top'), (3, -3, 'left', 'top')]
        for i, (dx, dy, ha, va) in enumerate(offs):
            if i == 0:
                continue
            e = r['corner_err'][i] / 10
            p = Tc[i]
            ax.text(p[0] + dx, p[1] + dy, f'{i + 1}: {e:.0f} cm', fontsize=6.8, color=C8, ha=ha, va=va, zorder=8)
        ax.text(2, 2, '1', fontsize=6.8, ha='left', va='bottom', color=DARK)
        pct = r['pct']
        ax.text(0.99, 0.02, f"wall length error (map − truth):\nB {pct['B']:+.0f}%   C {pct['C']:+.0f}%   D {pct['D']:+.0f}%",
                transform=ax.transAxes, fontsize=6.8, ha='right', va='bottom', color=DARK)
        for k, (xx, yy) in {'A': (-5, -45), 'B': (B / 2, 3), 'C': (B + 3, -36), 'D': (B + 29, -74),
                            'E': (B + 62, -45)}.items():
            ax.text(xx, yy, k, fontsize=8, fontweight='bold', color=WALLCOL[k],
                    ha='right' if k == 'A' else ('center' if k in 'BD' else 'left'),
                    va='bottom' if k == 'B' else ('top' if k == 'D' else 'center'))
        ax.set_xlim(-14, B + 59 + 36)
        ax.set_ylim(-112, 14)
        ax.set_xlabel('x (cm)')
        if letter == 'a':
            ax.set_ylabel('y (cm)')
        else:
            ax.set_yticklabels([])
        ax.text(0.09, 1.035, f'run {short(run)}', transform=ax.transAxes, fontsize=8.5, va='bottom')
        panel(ax, letter, x=0.0, y=1.03)
    h = [Line2D([], [], color='#9a9a9a', lw=3.2, label='true walls (tape measure)'),
         Line2D([], [], color=DARK, lw=1.3, label='robot map: fitted wall lines'),
         Line2D([], [], color=C1, lw=0.8, alpha=0.7, label='dead-reckoned body path'),
         Line2D([], [], ls='', marker='o', ms=3.5, color=GRAY, label='side / A/P contacts (colour = wall)'),
         Line2D([], [], ls='', marker='^', ms=4.5, color=DARK, label='front contacts'),
         Line2D([], [], color=C8, lw=0.8, marker='>', ms=3, label='corner position error')]
    fig.canvas.draw()
    y0 = axs[0].get_position().y0
    fig.legend(handles=h, loc='upper center', ncol=3, bbox_to_anchor=(0.5, y0 - 0.165), fontsize=7)
    save(fig, 'x8_fig4_maps.png')


# ---------------------------------------------------------------- Fig 5: accuracy
def fig_accuracy():
    ct = D.corner_table()
    F = D.fits()
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.6), gridspec_kw=dict(width_ratios=[1.05, 1, 1], wspace=0.42))
    # (a) corner angle error
    ax = axs[0]
    rng = np.random.default_rng(3)
    for k, kind in enumerate(['concave', 'convex']):
        sub = ct[ct.kind == kind]
        for _, r in sub.iterrows():
            jx = k + rng.uniform(-0.17, 0.17)
            ax.scatter(jx, r.err, s=20, color=RUNCOL[r.run], zorder=3, lw=0)
        ax.plot([k - 0.28, k + 0.28], [sub.err.mean()] * 2, color=DARK, lw=1.0)
    ax.axhline(0, color=GRAY, lw=0.7)
    ax.set_xticks([0, 1], [f'concave\n(n = {sum(ct.kind == "concave")})', f'convex\n(n = {sum(ct.kind == "convex")})'])
    ax.set_xlim(-0.6, 1.6)
    ax.set_ylim(-9, 11)
    ax.set_ylabel('|corner angle| − 90° (°)')
    e = ct.err.values
    ax.text(0.03, 0.03, f'all 12: mean |e| {np.abs(e).mean():.1f}°, RMS {np.sqrt((e ** 2).mean()):.1f}°',
            transform=ax.transAxes, fontsize=6.8, va='bottom')
    h = [Line2D([], [], ls='', marker='o', ms=4, color=c, label=short(r)) for r, c in RUNCOL.items()]
    ax.legend(handles=h, loc='upper left', fontsize=6.2, ncol=2, handletextpad=0.1, columnspacing=0.6,
              borderaxespad=0.2)
    ax.set_title('corner angle (online)', loc='left', fontsize=8.5)
    panel(ax, 'a', x=-0.3, y=1.03)
    # (b) wall length error
    ax = axs[1]
    mk = {'20261128_163441': 'o', '20261128_220025': 's'}
    for i, w in enumerate('BCD'):
        for j, run in enumerate(D.SUCCESS):
            for odo, fc in (('0.955', None), ('1.17', 'white')):
                v = F[f'{run}_{odo}']['pct'][w]
                x = i + (-0.12 if j == 0 else 0.12)
                col = RUNCOL[run]
                ax.scatter(x, v, s=24, marker=mk[run], facecolor=fc or col, edgecolor=col, lw=1.0, zorder=3)
            a = F[f'{run}_0.955']['pct'][w]
            b = F[f'{run}_1.17']['pct'][w]
            ax.plot([x, x], [a, b], color=RUNCOL[run], lw=0.6, alpha=0.6, zorder=2)
    ax.axhline(0, color=GRAY, lw=0.7)
    ax.set_xticks([0, 1, 2], ['B\n117 cm', 'C\n71 cm', 'D\n59 cm'])
    ax.set_xlim(-0.5, 2.5)
    ax.set_ylabel('map length − truth (%)')
    h = [Line2D([], [], ls='', marker='o', ms=4.5, color=GRAY, label='scale 0.955 (open floor)'),
         Line2D([], [], ls='', marker='o', ms=4.5, mfc='white', mec=GRAY, label='scale 1.17 (wall-B site)')]
    ax.legend(handles=h, loc='upper left', fontsize=6.4, handletextpad=0.2, borderaxespad=0.2)
    ax.set_ylim(-30, 62)
    ax.set_title('wall length', loc='left', fontsize=8.5)
    panel(ax, 'b', x=-0.3, y=1.03)
    # (c) corner position error
    ax = axs[2]
    for i in (1, 2, 3):
        for j, run in enumerate(D.SUCCESS):
            x = i - 1 + (-0.12 if j == 0 else 0.12)
            col = RUNCOL[run]
            a = F[f'{run}_0.955']['corner_err'][i] / 10
            b = F[f'{run}_1.17']['corner_err'][i] / 10
            ax.plot([x, x], [a, b], color=col, lw=0.6, alpha=0.6, zorder=2)
            ax.scatter(x, a, s=24, marker=mk[run], color=col, zorder=3)
            ax.scatter(x, b, s=24, marker=mk[run], facecolor='white', edgecolor=col, lw=1.0, zorder=3)
    ax.set_xticks([0, 1, 2], ['2', '3', '4'])
    ax.set_xlabel('corner')
    ax.set_xlim(-0.5, 2.5)
    ax.set_ylim(0, 40)
    ax.set_ylabel('corner position error (cm)')
    h = [Line2D([], [], ls='', marker='o', ms=4.5, color=RUNCOL[D.SUCCESS[0]], label=short(D.SUCCESS[0])),
         Line2D([], [], ls='', marker='s', ms=4.5, color=RUNCOL[D.SUCCESS[1]], label=short(D.SUCCESS[1]))]
    ax.legend(handles=h, loc='upper left', fontsize=6.4, handletextpad=0.2, borderaxespad=0.2)
    ax.set_title('corner position', loc='left', fontsize=8.5)
    panel(ax, 'c', x=-0.3, y=1.03)
    save(fig, 'x8_fig5_accuracy.png')


# ---------------------------------------------------------------- Fig 6: control trace of run 22:00
EXCLUDE = {('20261128_161113', 'C', 322.0), ('20261128_163441', 'C', 267.0)}   # toe brushing past a wall end


def slips(run):
    return [s for s in D.slip_intervals(run) if (run, s['wall'], s['along']) not in EXCLUDE]


def fig_trace(run='20261128_220025'):
    st = D.steps(run)
    t0 = D.sec(st['t'].iloc[0])
    rd = D.side_readings(run)
    sl = slips(run)
    cn = D.corners(run)
    tc = [(D.sec(t) - t0) / 60 for t in cn['t']]
    tend = (D.sec(st['t'].iloc[-1]) - t0) / 60
    fig, axs = plt.subplots(2, 1, figsize=(7.0, 3.9), sharex=True, gridspec_kw=dict(height_ratios=[1.15, 1],
                                                                                     hspace=0.12))
    ax = axs[0]
    ax.axhspan(15, 40, color=BAND, zorder=0)
    ax.axhline(25, color=GRAY, lw=0.8, ls=(0, (4, 2)))
    for r in rd:
        w = 'ABCDE'[r['wall']]
        col = WALLCOL[w]
        ax.scatter(r['t'] / 60, r['gap'], s=16, facecolor='white' if r['after_strafe'] else col, edgecolor=col,
                   lw=1.0, zorder=3)
    # connect strafe corrections
    for a, b in zip(rd, rd[1:]):
        if b['after_strafe'] and a['wall'] == b['wall']:
            ax.annotate('', xy=(b['t'] / 60, b['gap']), xytext=(a['t'] / 60, a['gap']),
                        arrowprops=dict(arrowstyle='-|>', color='#b0b0b0', lw=0.6, mutation_scale=5,
                                        shrinkA=2.5, shrinkB=2.5), zorder=2)
    ax.set_ylabel('side gap (mm)')
    ax.set_ylim(-2, 66)
    ax.text(8.55, 40.8, 'keep band 15–40 mm,\ntarget 25 mm', fontsize=6.8, color=GRAY, va='bottom')
    h = [Line2D([], [], ls='', marker='o', ms=4, color=DARK, label='first side probe of a step'),
         Line2D([], [], ls='', marker='o', ms=4, mfc='white', mec=DARK, label='after a strafe (arrow)')]
    ax.legend(handles=h, loc='lower right', bbox_to_anchor=(1.0, 0.99), ncol=2, fontsize=6.8, borderaxespad=0.1)
    panel(ax, 'a', x=-0.075, y=1.0)
    ax = axs[1]
    # drift_deg as a step function
    tt, dd = [0.0], [D.DRIFT0[run]]
    wall_of = []
    for _, r in st.iterrows():
        if r['ev'] == 'drift':
            tt.append((D.sec(r['t']) - t0) / 60)
            dd.append(float(r['drift_deg']))
    tt.append(tend)
    dd.append(dd[-1])
    ax.step(tt, dd, where='post', color=C2, lw=1.4, label='feed-forward drift_deg (commanded)')
    for s_ in sl:
        ax.scatter(s_['t'] / 60, s_['slip'], s=16, color=C1, zorder=3)
    ax.scatter([], [], s=16, color=C1, label='residual slip measured by the next side probe')
    ax.axhline(0, color=GRAY, lw=0.7)
    ax.set_ylabel('angle (°)\n+ = away from the wall')
    ax.set_ylim(-22, 36)
    ax.legend(loc='upper right', fontsize=6.8, borderaxespad=0.1)
    ax.set_xlabel('time since start (min)')
    panel(ax, 'b', x=-0.075, y=1.0)
    for ax in axs:
        for t in tc:
            ax.axvline(t, color=DARK, lw=0.6, ls=':')
        ax.set_xlim(0, max(tend, tc[-1]) + 0.25)
    bounds = [0] + tc
    for k, (a, b) in enumerate(zip(bounds, bounds[1:])):
        axs[0].text((a + b) / 2, 62, 'wall ' + 'ABCDE'[k], color=WALLCOL['ABCDE'[k]],
                    fontsize=8.5, fontweight='bold', ha='center', va='top')
    for k, t in enumerate(tc):
        axs[0].text(t + 0.05, 2, f'corner {k + 1}', fontsize=6.4, color=DARK, rotation=90, va='bottom')
    save(fig, 'x8_fig6_trace.png')


# ---------------------------------------------------------------- Fig 7: odometry scale and slip
ODO_TESTS = [  # (label, values real/raw odometry, battery V, log)
    ('open floor, forward 10 × 50 mm', [0.960, 0.957, 0.939], '20261128_172319'),
    ('open floor, forward + X8 probes', [0.964, 0.957], '20261128_173245'),
    ('open floor, backward 4 × 50 mm', [0.862, 0.930, 0.927], '20261128_182844'),
    ('wall-B site, forward + probes', [1.158], '20261128_222746'),
    ('wall-B site, drift 6 / 12 / 20°', [1.146, 1.184, 1.167], '20261128_223627'),
    ('open floor, strafe left 5 × 30', [0.584, 0.606, 0.607], '20261128_181154'),
    ('open floor, strafe right 5 × 30', [0.848, 0.907, 0.741], '20261128_181523'),
]


def fig_odometry():
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 3.0), gridspec_kw=dict(width_ratios=[1.0, 1.15], wspace=0.6))
    ax = axs[0]
    n = len(ODO_TESTS)
    for i, (lab, vals, log) in enumerate(ODO_TESTS):
        y = n - 1 - i
        col = C2 if 'wall-B' in lab else (GRAY if 'strafe' in lab else C1)
        ax.scatter(vals, [y] * len(vals), s=20, color=col, zorder=3, lw=0)
        v = D.battery(log)
        ax.text(1.31, y, f'{v:.1f} V', fontsize=6.6, va='center', ha='right', color=GRAY)
    ax.axvline(0.955, color=DARK, lw=0.8, ls=(0, (4, 2)))
    ax.text(0.955, n - 0.35, 'ODO_SCALE 0.955', fontsize=6.6, ha='center', va='bottom')
    ax.set_yticks(range(n), [t[0] for t in ODO_TESTS][::-1], fontsize=7)
    ax.set_xlim(0.5, 1.32)
    ax.set_ylim(-0.6, n - 0.1)
    ax.set_xlabel('real distance / raw odometry')
    ax.grid(axis='y', visible=False)
    ax.text(1.31, n - 0.35, 'battery', fontsize=6.6, ha='right', va='bottom', color=GRAY)
    panel(ax, 'a', x=-0.95, y=1.02)

    ax = axs[1]
    allsl = []
    for run in D.ATTEMPTS:
        allsl += slips(run)
    A = [s_ for s_ in allsl if s_['wall'] == 'A']
    O = [s_ for s_ in allsl if s_['wall'] != 'A']
    xx = np.array([0, 34])
    for S, lab in ((30, 'drift + slip = 30°'), (8, '= 8°')):
        ax.plot(xx, S - xx, color='#c8c8c8', lw=0.8, ls=(0, (4, 2)), zorder=1)
    ax.text(31.5, -1.5 + 0, 'drift + slip = 30°', fontsize=6.4, color=GRAY, ha='right', va='top', rotation=0)
    ax.text(22.5, -17.5, 'drift + slip = 8°', fontsize=6.4, color=GRAY, ha='right', va='center')
    ax.scatter([s_['drift'] for s_ in O], [s_['slip'] for s_ in O], s=16, color=C1, alpha=0.8, lw=0, zorder=3,
               label=f'walls B–D, in the follower (n = {len(O)})')
    ax.scatter([s_['drift'] for s_ in A], [s_['slip'] for s_ in A], s=18, color=C3, lw=0, zorder=4,
               label=f'start wall A, in the follower (n = {len(A)})')
    ax.scatter([9, 9, 9], [1.26, 1.42, 3.15], s=28, marker='D', facecolor='white', edgecolor=DARK, lw=0.9, zorder=5,
               label='open floor, straight walk only')
    ax.scatter([12], [8.6], s=28, marker='D', facecolor='white', edgecolor=C3, lw=1.1, zorder=5,
               label='start wall A, straight walk only')
    ax.axhline(0, color=GRAY, lw=0.7)
    ax.set_xlim(0, 32)
    ax.set_ylim(-20, 33)
    ax.set_xlabel('feed-forward drift_deg in force (°)')
    ax.set_ylabel('residual slip per interval (°)\n+ = away from the wall')
    ax.legend(loc='upper center', bbox_to_anchor=(0.42, -0.2), ncol=2, fontsize=6.3, handletextpad=0.2,
              columnspacing=0.8)
    panel(ax, 'b', x=-0.3, y=1.02)
    print('A sum', np.round([s_['drift'] + s_['slip'] for s_ in A], 1), 'mean', np.mean([s_['drift'] + s_['slip'] for s_ in A]).round(1),
          'sd', np.std([s_['drift'] + s_['slip'] for s_ in A], ddof=1).round(1))
    print('BCD sum mean', np.mean([s_['drift'] + s_['slip'] for s_ in O]).round(1), 'sd',
          np.std([s_['drift'] + s_['slip'] for s_ in O], ddof=1).round(1), 'n', len(O),
          'resid slip sd', np.std([s_['slip'] for s_ in O], ddof=1).round(1), 'mean', np.mean([s_['slip'] for s_ in O]).round(1))
    save(fig, 'x8_fig7_odometry_slip.png')


# ---------------------------------------------------------------- Fig 8: time budget
def fig_time():
    fig, ax = plt.subplots(figsize=(7.0, 1.55))
    cats = [('probe', 'probing (standing)', C1), ('walk', 'walking', C3), ('strafe', 'strafing', C4),
            ('turn', 'turning', C7), ('stand', 'standing between commands', '#bdbdbd')]
    for i, run in enumerate(D.SUCCESS[::-1]):
        tb = D.time_budget(run)
        left = 0
        for key, lab, col in cats:
            v = tb[key] / 60
            ax.barh(i, v, left=left, color=col, height=0.55, label=lab if i == 0 else None, edgecolor='white', lw=0.5)
            if v > 0.9:
                ax.text(left + v / 2, i, f'{100 * tb[key] / tb["total"]:.0f}%', ha='center', va='center',
                        fontsize=6.8, color='white' if key in ('probe', 'turn') else DARK)
            left += v
        ax.text(left + 0.15, i, f'{tb["total"] / 60:.1f} min, {tb["n_probe"]} probes', va='center', fontsize=7)
    ax.set_yticks([0, 1], [f'run {short(r)}' for r in D.SUCCESS[::-1]])
    ax.set_xlabel('time (min)')
    ax.set_xlim(0, 21.5)
    ax.grid(axis='y', visible=False)
    ax.legend(loc='upper center', bbox_to_anchor=(0.45, -0.42), ncol=5, fontsize=6.8, handlelength=1.2,
              columnspacing=1.0)
    save(fig, 'x8_fig8_time.png')


if __name__ == '__main__':
    want = sys.argv[1:]
    for name, fn in [('course', fig_course), ('algorithm', fig_algorithm), ('probes', fig_probes), ('maps', fig_maps), ('accuracy', fig_accuracy), ('trace', fig_trace), ('odometry', fig_odometry), ('time', fig_time)]:
        if not want or name in want:
            fn()
