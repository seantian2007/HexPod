"""Dec 12 experiment field: ground truth from tape + compass (Sean, 2026-12-12).

Input: 10 walls A-J in loop order, length (cm, tape) and compass heading (deg, direction of
travel, 0 = N, 90 = E). The raw traverse does not close (compass error), so the closure error is
distributed by weighted least squares: minimise sum (dL/sL)^2 + (dh/sh)^2 subject to the loop
closing exactly (sL = tape sigma, sh = compass sigma). Writes
  code/dec12_course.json                      truth file (same format as x9_course.json)
  docs/experiments/figures/dec12_fig1_course.png
  docs/experiments/dec12_course.md            wall table + caption
Run from code/:  python3 docs/experiments/scripts/dec12_course.py
"""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from style import CODE, DARK, GRAY, C1, C8, plt, save  # noqa: E402

NAMES = list("ABCDEFGHIJ")
L0 = np.array([133, 103, 53, 69, 71, 70, 76, 52, 152, 212], float)      # cm
H0 = np.array([180, 225, 270, 0, 270, 180, 270, 0, 22, 88], float)      # deg, compass
SIG_L = 1.0      # cm, tape (incl. where exactly a corner is)
SIG_H = 3.0      # deg, compass ("good to a few degrees")


def xy(L, H):
    """Corner coordinates (E, N), corner 0 = start of wall A at the origin."""
    h = np.radians(H)
    d = np.c_[L * np.sin(h), L * np.cos(h)]
    return np.vstack([[0, 0], np.cumsum(d, axis=0)])


def adjust(L0, H0):
    """Constrained weighted LS (Gauss-Newton with Lagrange multipliers on the 2 closure equations)."""
    p0 = np.r_[L0, np.radians(H0)]
    W = np.diag(np.r_[np.full(len(L0), SIG_L ** -2), np.full(len(L0), np.radians(SIG_H) ** -2)])
    p = p0.copy()
    n = len(L0)
    for _ in range(20):
        L, h = p[:n], p[n:]
        c = np.array([np.sum(L * np.sin(h)), np.sum(L * np.cos(h))])
        J = np.zeros((2, 2 * n))
        J[0, :n], J[1, :n] = np.sin(h), np.cos(h)
        J[0, n:], J[1, n:] = L * np.cos(h), -L * np.sin(h)
        # minimise (p-p0)' W (p-p0) s.t. c + J dp = 0, dp = p_new - p
        K = np.block([[W, J.T], [J, np.zeros((2, 2))]])
        rhs = np.r_[W @ (p0 - p), -c]
        dp = np.linalg.solve(K, rhs)[:2 * n]
        p = p + dp
        if np.abs(dp).max() < 1e-10:
            break
    return p[:n], np.degrees(p[n:]) % 360


def turns(H):
    """Turn at the end of each wall (deg, + = right / concave for a wall on the robot's left)."""
    return np.array([((H[(i + 1) % len(H)] - H[i] + 180) % 360) - 180 for i in range(len(H))])


def main():
    P0 = xy(L0, H0)
    mis = P0[-1] - P0[0]
    L, H = adjust(L0, H0)
    P = xy(L, H)
    T0, T = turns(H0), turns(H)
    perim = L0.sum()
    print(f'raw misclosure {np.hypot(*mis):.1f} cm (E {mis[0]:+.1f}, N {mis[1]:+.1f}), perimeter {perim:.0f} cm')
    print(f'adjusted closure {np.hypot(*(P[-1] - P[0])):.2e} cm; sum of turns {T0.sum():+.0f} deg')
    for i in range(10):
        print(f'  {NAMES[i]}  L {L0[i]:5.0f} -> {L[i]:6.1f}  h {H0[i]:5.0f} -> {H[i]:6.1f}  turn {T[i]:+6.1f}')

    # ---- truth file (x9_course.json format; walls rounded to 0.1 cm, turns to 0.1 deg)
    truth = dict(names=NAMES, walls=[round(float(v), 1) for v in L], turns=[round(float(v), 1) for v in T],
                 headings_deg=[round(float(v), 1) for v in H],
                 measured=dict(walls_cm=L0.tolist(), compass_deg=H0.tolist(),
                               misclosure_cm=round(float(np.hypot(*mis)), 1)),
                 heights_cm=[None] * 10, start=None,
                 note=('Sean 2026-12-12, tape + compass; closure error distributed by weighted LS '
                       f'(tape {SIG_L} cm, compass {SIG_H} deg). turns + = right (concave), at the end of each '
                       'wall (A->B ... J->A). Start pose not measured yet.'))
    with open(os.path.join(CODE, 'dec12_course.json'), 'w') as fh:
        json.dump(truth, fh, indent=1)

    # ---- figure
    fig, ax = plt.subplots(figsize=(5.2, 4.6))
    ax.grid(False)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.set_xticks([]), ax.set_yticks([])
    # walls with hatch band on the outside (left of travel = outside of the room)
    for i in range(10):
        a, b = P[i], P[i + 1]
        d = (b - a) / np.linalg.norm(b - a)
        lft = np.array([-d[1], d[0]])
        band = np.array([a, b, b + 4 * lft, a + 4 * lft])
        ax.fill(band[:, 0], band[:, 1], color='#d9d9d9', lw=0, zorder=1)
        ax.plot([a[0], b[0]], [a[1], b[1]], color=DARK, lw=2.0, solid_capstyle='round', zorder=3)
        m = (a + b) / 2 + 11 * lft
        ang = math.degrees(math.atan2(d[1], d[0]))
        if ang > 90 or ang < -90:
            ang += 180
        txt = ax.text(m[0], m[1], NAMES[i], ha='center', va='center', fontsize=10, fontweight='bold', zorder=5)
        mm = (a + b) / 2 + 20 * lft
        ax.text(mm[0], mm[1], f'{L[i]:.0f}', ha='center', va='center', fontsize=7, color='#555555',
                rotation=ang, rotation_mode='anchor', zorder=5)
    # raw traverse (dashed) and its misclosure
    ax.plot(P0[:, 0], P0[:, 1], ls=(0, (3, 2)), color=GRAY, lw=0.8, zorder=2, label='raw tape + compass')
    ax.annotate('', xy=P0[0], xytext=P0[-1], arrowprops=dict(arrowstyle='<->', color=C8, lw=0.8), zorder=6)
    # corners: filled = concave (right turn), open = convex (left turn)
    for k in range(10):
        c = P[k + 1]
        conv = T[k] < 0
        ax.plot(c[0], c[1], 'o', ms=5, mfc='white' if conv else C1, mec=C1, mew=1.1, zorder=6)
        nxt, prv = P[(k + 2) % 11 if k + 2 <= 10 else 1], P[k]
        bis = (prv - c) / np.linalg.norm(prv - c) + (nxt - c) / np.linalg.norm(nxt - c)
        bis = bis / (np.linalg.norm(bis) + 1e-9)
        q = c + 15 * bis * (1 if not conv else -1)
        ax.text(q[0], q[1], f'{k + 1}\n{T[k]:+.0f}°', ha='center', va='center', fontsize=6.8, color=C1,
                zorder=6, linespacing=0.95)
    # start arrow on wall A
    ax.annotate('', xy=P[0] + (P[1] - P[0]) * 0.32, xytext=P[0] + (P[1] - P[0]) * 0.12,
                arrowprops=dict(arrowstyle='-|>', color=DARK, lw=1.0), zorder=6)
    # scale bar + north arrow
    x0, y0 = P[:, 0].max() - 50, P[:, 1].min() - 22
    ax.plot([x0, x0 + 50], [y0, y0], color='black', lw=2)
    for xx in (x0, x0 + 50):
        ax.plot([xx, xx], [y0 - 2, y0 + 2], color='black', lw=1)
    ax.text(x0 + 25, y0 - 6, '50 cm', ha='center', va='top', fontsize=7.5)
    nx, ny = P[:, 0].max() + 5, P[:, 1].min() + 25
    ax.annotate('', xy=(nx, ny + 22), xytext=(nx, ny), arrowprops=dict(arrowstyle='-|>', color='black', lw=1))
    ax.text(nx, ny + 25, 'N', ha='center', va='bottom', fontsize=8, fontweight='bold')
    from matplotlib.lines import Line2D
    h = [Line2D([], [], color=DARK, lw=2, label='wall (adjusted, closed)'),
         Line2D([], [], color=GRAY, lw=0.8, ls=(0, (3, 2)), label=f'raw traverse, misclosure {np.hypot(*mis):.1f} cm'),
         Line2D([], [], marker='o', ls='', mfc=C1, mec=C1, label='concave corner (right turn)'),
         Line2D([], [], marker='o', ls='', mfc='white', mec=C1, label='convex corner (left turn)')]
    ax.legend(handles=h, loc='center', bbox_to_anchor=(0.6, 0.62), fontsize=6.8)
    ax.set_aspect('equal')
    ax.margins(0.08)
    out = save(fig, 'dec12_fig1_course.png')

    # ---- table + caption
    rows = '\n'.join(f'| {NAMES[i]} | {L0[i]:.0f} | {H0[i]:.0f} | {L[i]:.1f} | {H[i]:.1f} | {L[i] - L0[i]:+.1f} | '
                     f'{((H[i] - H0[i] + 180) % 360) - 180:+.1f} | {T[i]:+.1f} ({"convex" if T[i] < 0 else "concave"}) |'
                     for i in range(10))
    md = f"""# Dec 12 experiment field: ground truth

Measured by Sean on 2026-12-12 with a tape measure (wall lengths) and a compass (heading of travel
along each wall, 0 = N, 90 = E). Robot walks A -> J with the wall on its left (clockwise seen from
above, so the field is a room). Generated by `docs/experiments/scripts/dec12_course.py`; truth file
for the map report: `dec12_course.json` (`--truth dec12_course.json`).

![field](figures/dec12_fig1_course.png)

**Fig. 1.** Ground truth of the Dec 12 field: 10 walls A-J (bold, hatching on the wall side), lengths
in cm, corners 1-10 at the end of each wall with the turn angle (+ = right, concave; open circles =
the two convex corners of the added obstacle, D->E and E->F). The raw tape-and-compass traverse
(dashed) misses closing by {np.hypot(*mis):.1f} cm (red arrow, {100 * np.hypot(*mis) / perim:.1f} % of the
{perim:.0f} cm perimeter); the closure error is distributed by weighted least squares (tape sigma
{SIG_L:.0f} cm, compass sigma {SIG_H:.0f} deg), which changes no length by more than
{np.abs(L - L0).max():.1f} cm and no heading by more than
{np.abs(((H - H0 + 180) % 360) - 180).max():.1f} deg. Arrow on A: direction of travel.

| Wall | Tape (cm) | Compass (deg) | Adjusted length (cm) | Adjusted heading (deg) | dL (cm) | dh (deg) | Turn at end (deg) |
|---|---|---|---|---|---|---|---|
{rows}

Sum of turns: {T.sum():+.0f} deg (room). Raw misclosure: E {mis[0]:+.1f} cm, N {mis[1]:+.1f} cm.
"""
    with open(os.path.join(CODE, 'docs', 'experiments', 'dec12_course.md'), 'w') as fh:
        fh.write(md)
    print('wrote dec12_course.json, dec12_course.md,', out)


if __name__ == '__main__':
    main()
