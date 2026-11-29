import os, numpy as np, pandas as pd
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle, FancyArrowPatch
from style import *
from x4_feat import halfcycles, label, EV1, MK2

def rd(f): return pd.read_csv(os.path.join(LOGS, f))

# ---------------- Fig 1: gyro (X1 + X2) ----------------
d = rd('20261125_145940.csv'); t = (d.t_ms - d.t_ms.iloc[0]) / 1000
dt = np.r_[0.02, np.diff(d.t_ms) / 1000]; gz = d.gz.values
b10 = gz[t < 10].mean(); bm = gz.mean()
fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.35), gridspec_kw=dict(width_ratios=[1, 1, 1.15], wspace=0.42))
ax = axs[0]
ax.plot(t / 60, np.cumsum(gz * dt), color=GRAY, label='no bias removal')
ax.set_xlabel('time (min)'); ax.set_ylabel('integrated heading (deg)')
ax.set_title('X1 stationary, raw', loc='left')
ax.text(5.3, 226, '226°', ha='right', va='bottom', fontsize=7.5)
panel(ax, 'a', x=-0.3)
ax = axs[1]
y1 = np.cumsum((gz - b10) * dt); y2 = np.cumsum((gz - bm) * dt)
ax.plot(t / 60, y1, color=C2, label='bias from first 10 s')
ax.plot(t / 60, y2, color=C1, label='bias = session mean')
ax.axhspan(-2, 2, color=BAND, zorder=0)
ax.text(0.1, 2.15, 'target ±2° / 5 min', fontsize=7, color='#666', va='bottom')
ax.set_xlabel('time (min)'); ax.set_ylabel('heading error (deg)'); ax.set_ylim(-2.5, 4.4)
ax.text(5.35, y1[-1] + 0.1, f'{y1[-1]:.1f}°', ha='right', va='bottom', fontsize=7.5, color=DARK)
ax.text(5.35, 0.75, f'max |e| {np.abs(y2).max():.2f}°', ha='right', va='bottom', fontsize=7.5, color=DARK)
ax.legend(loc='lower left', handlelength=1.4)
ax.set_title('X1 bias removed', loc='left'); panel(ax, 'b', x=-0.3)
# X2
ax = axs[2]
res = []
for f, sgn, lab in [('20261125_150704.csv', -1, 'CW'), ('20261125_150930.csv', 1, 'CCW')]:
    e = rd(f); dtt = np.r_[0.02, np.diff(e.t_ms) / 1000]
    mv = (e.w.abs() > 0).values; i0 = np.argmax(mv)
    b = e.gz[:max(i0 - 10, 50)].mean()
    gy = np.cumsum((e.gz - b) * dtt) * sgn
    cmd = (e.odo_yaw - e.odo_yaw.iloc[0]) * sgn
    res.append((lab, gy.iloc[-1], cmd.iloc[-1]))
for k, (lab, g, c) in enumerate(res):
    ax.plot([g, c], [k, k], color=LIGHT, lw=3, zorder=1)
    ax.scatter(g, k, s=36, color=C1, zorder=3, label='gyro integral' if k == 0 else None)
    ax.scatter(c, k, s=36, marker='s', color=C2, zorder=3, label='commanded (gait model)' if k == 0 else None)
    ax.text(g, k + 0.22, f'{g:.0f}° ({(g/1440-1)*100:+.1f}%)', ha='center', fontsize=6.8)
    ax.text(c, k - 0.22, f'{c:.0f}°\nreal/cmd {1440/c:.2f}', ha='center', va='top', fontsize=6.8)
ax.axvline(1440, color=DARK, lw=0.8)
ax.text(1447, 1.55, 'truth 1440°', fontsize=7, va='center')
ax.set_yticks([0, 1]); ax.set_yticklabels([r[0] for r in res]); ax.set_ylim(-0.8, 1.8)
ax.set_xlim(1380, 1900); ax.set_xlabel('total heading after 4 turns (deg)')
ax.grid(axis='y', visible=False)
ax.legend(loc='lower right', handletextpad=0.2, fontsize=6.8, bbox_to_anchor=(1.02, -0.02))
ax.set_title('X2 in-place rotation', loc='left'); panel(ax, 'c', x=-0.2)
save(fig, 'x15_fig1_gyro.png')
print('X1', b10, bm, y1[-1], np.abs(y2).max(), 'X2', res)

# ---------------- Fig 2: X3 odometry ----------------
glue = {30: [25.5, 25.5, 25, 24.5], 50: [43, 43, 43.5], 100: [85, 84, 84.5, 83.5]}
pla = {'carpet': [25, 26, 25.5, 25], 'marble': [23, 23.5, 24]}
fig, axs = plt.subplots(1, 2, figsize=(6.4, 2.4), gridspec_kw=dict(width_ratios=[1.25, 1], wspace=0.35))
ax = axs[0]
allr = []
for c, ms in glue.items():
    ax.scatter([c] * len(ms), ms, s=18, color=C1, zorder=3, edgecolor='white', linewidth=0.5)
    allr += [m / c for m in ms]
k = np.sum([c * m for c, ms in glue.items() for m in ms]) / np.sum([c * c for c, ms in glue.items() for m in ms])
xx = np.array([0, 110])
ax.plot(xx, xx, color=GRAY, lw=0.8); ax.text(52, 57, 'real = commanded', fontsize=7, color='#666', rotation=45, ha='center')
ax.plot(xx, k * xx, color=C1, lw=1.0)
ax.text(108, 8, f'real = {k:.3f} × commanded\n(LSQ through origin, n = 11)', fontsize=7, color=DARK, ha='right')
ax.set_xlim(0, 110); ax.set_ylim(0, 110); ax.set_aspect('equal')
ax.set_xlabel('commanded distance (cm)'); ax.set_ylabel('measured distance (cm)')
ax.set_title('X3 straight walk, hot-glue toes', loc='left'); panel(ax, 'a', x=-0.25)
ax = axs[1]
groups = [('30 cm', [m / 30 for m in glue[30]], C1), ('50 cm', [m / 50 for m in glue[50]], C1),
          ('100 cm', [m / 100 for m in glue[100]], C1),
          ('carpet\n(PLA)*', [m / 29.64 for m in pla['carpet']], GRAY), ('marble\n(PLA)*', [m / 29.64 for m in pla['marble']], GRAY)]
for i, (g, r, col) in enumerate(groups):
    jit = np.linspace(-0.12, 0.12, len(r))
    ax.scatter(i + jit, r, s=16, color=col, zorder=3, edgecolor='white', linewidth=0.5)
    ax.plot([i - 0.25, i + 0.25], [np.mean(r)] * 2, color=DARK, lw=1.0)
    ax.text(i, np.mean(r) + 0.022, f'{np.mean(r):.3f}', ha='center', fontsize=6.8)
ax.set_xticks(range(len(groups))); ax.set_xticklabels([g[0] for g in groups], fontsize=7)
ax.set_ylabel('measured / commanded'); ax.set_ylim(0.74, 0.92)
ax.set_title('ratio by condition', loc='left'); panel(ax, 'b', x=-0.25)
ax.text(1.0, -0.27, '* 11-14, PLA toes, commanded 29.64 cm', transform=ax.transAxes, ha='right', fontsize=6.5, color='#666')
save(fig, 'x15_fig2_odometry.png')
print('X3 k', k, 'mean ratio', np.mean(allr), 'std', np.std(allr, ddof=1), [np.mean(g[1]) for g in groups])

# ---------------- Fig 3: X4 current time series ----------------
fig, axs = plt.subplots(2, 1, figsize=(7.2, 3.6), sharey=True, gridspec_kw=dict(hspace=0.55))
X4 = {}
for sess, f, ax in [(1, '20261125_154551.csv', axs[0]), (2, '20261125_161828.csv', axs[1])]:
    dd, tt, df = halfcycles(f); df = label(df, sess)
    if sess == 1:   # end key of the 53.5-54.7 s contact was pressed early: the next half-cycle is still on the wall
        df.loc[(df.t0 > 54.7) & (df.t0 < 54.9), 'ev'] = 2
    df['det'] = (df.imax > 1800) & (df.gzstd > 6)
    X4[sess] = df
    # 0.2 s max envelope
    bins = (tt // 0.2).astype(int); env = dd.groupby(bins).i_mA.max(); te = env.index * 0.2
    ax.plot(te, env.values / 1000, color=GRAY, lw=0.7)
    if sess == 1:
        for a, b in EV1:
            ax.axvspan(a, b if b != 54.7 else 56.06, color=C1, alpha=0.13, lw=0)
    else:
        for m in MK2:
            ax.axvline(m, color=C1, lw=0.9)
    w = df[df.spd > 40]
    for _, r in w.iterrows():
        tm = (r.t0 + r.t1) / 2
        if r.det:
            ax.scatter(tm, r.imax / 1000, s=22, color=C2, zorder=4, edgecolor='white', linewidth=0.5)
    ax.axhline(1.8, color=DARK, lw=0.7)
    ax.text(tt[-1], 1.83, '1.8 A', fontsize=6.8, ha='right', va='bottom')
    ax.set_xlim(0, tt[-1]); ax.set_ylim(0.3, 2.6)
    ax.set_ylabel('total current (A)')
    nd = sum(w[w.ev == k].det.any() for k in sorted(set(w.ev[w.ev >= 0])))
    ne = len(set(w.ev[w.ev >= 0]))
    ax.set_title(f'X4 session {sess}: {nd}/{ne} collisions detected, '
                 f'{int(((w.ev < 0) & w.det).sum())}/{int((w.ev < 0).sum())} free half-cycles flagged', loc='left')
    panel(ax, 'ab'[sess - 1], x=-0.08)
axs[1].set_xlabel('time (s)')
from matplotlib.lines import Line2D
h = [Rectangle((0, 0), 1, 1, color=C1, alpha=0.13), Line2D([], [], color=C1, lw=0.9),
     Line2D([], [], color=GRAY, lw=0.7), Line2D([], [], marker='o', color=C2, lw=0, markersize=4.5)]
fig.legend(h, ['wall contact (operator key, start–end)', 'contact onset (operator key)', 'total current, 0.2 s max',
                  'half-cycle flagged by rule'], loc='lower center', ncol=2, bbox_to_anchor=(0.5, -0.1), handlelength=1.5)
save(fig, 'x15_fig3_collision_timeseries.png')

# ---------------- Fig 4: X4 feature scatter ----------------
fig, ax = plt.subplots(figsize=(3.6, 2.7))
allw = pd.concat([X4[1][X4[1].spd > 40].assign(s=1), X4[2][X4[2].spd > 40].assign(s=2)])
fr = allw[allw.ev < 0]; co = allw[allw.ev >= 0]
ax.scatter(fr.gzstd, fr.imax / 1000, s=12, color=GRAY, alpha=0.75, label=f'free walking (n={len(fr)})', edgecolor='none')
for s, mk in [(1, 'o'), (2, 's')]:
    c = co[co.s == s]
    ax.scatter(c.gzstd, c.imax / 1000, s=20, marker=mk, color=C2, label=f'on wall, session {s} (n={len(c)})', edgecolor='white', linewidth=0.5, zorder=3)
ax.add_patch(Rectangle((6, 1.8), 4, 1.0, color=C2, alpha=0.08, lw=0))
ax.axvline(6, color=DARK, lw=0.7); ax.axhline(1.8, color=DARK, lw=0.7)
ax.text(6.15, 2.5, 'rule: collision', fontsize=7)
ax.set_xlim(0, 9.5); ax.set_ylim(1.0, 2.6)
ax.set_xlabel('gz std within half-cycle (deg/s)'); ax.set_ylabel('peak current in half-cycle (A)')
ax.legend(loc='lower right', handletextpad=0.3)
save(fig, 'x15_fig4_collision_features.png')
print('X4 free', len(fr), 'contact hc', len(co), 'free max I', fr.imax.max(), 'free max gzstd', fr.gzstd.max())

# ---------------- Fig 5: X5 probe ----------------
a = rd('probe_20261125_155101.csv'); b = rd('probe_20261125_155659.csv'); c = rd('probe_20261125_161538.csv')
fig = plt.figure(figsize=(7.2, 2.6))
gs = fig.add_gridspec(1, 3, width_ratios=[1.0, 1.25, 0.85], wspace=0.5)
# (a) schematic
ax = fig.add_subplot(gs[0]); ax.set_aspect('equal'); ax.axis('off')
R = 98.4; ang = np.deg2rad([30, 90, 150, 210, 270, 330])
cx, cy = R * np.cos(ang), R * np.sin(ang)
P = lambda x, y: (-y, x)   # body (x fwd, y left) -> plot (left = left, up = forward)
ax.add_patch(Polygon([P(x, y) for x, y in zip(cx, cy)], closed=True, fc='#f2f2f2', ec=DARK, lw=0.8))
for k, (x0, y0) in enumerate(zip(cx, cy)):
    tx, ty = 260.4 * np.cos(ang[k]), 260.4 * np.sin(ang[k])
    ax.plot(*zip(P(x0, y0), P(tx, ty)), color=DARK, lw=1.0)
    ax.scatter(*P(tx, ty), s=10, color=DARK, zorder=3)
names = {0: 'L1', 1: 'L2', 2: 'L3', 3: 'R3', 4: 'R2', 5: 'R1'}
for k, nm in names.items():
    tx, ty = 290 * np.cos(ang[k]), 290 * np.sin(ang[k])
    ax.text(*P(tx, ty + (0 if nm != 'L2' else 0)), nm, fontsize=6.5, ha='center', va='center', color='#555') if nm != 'L2' else ax.text(*P(-40, 245), nm, fontsize=6.5, ha='center', va='center', color='#555')
gap = 30; yw = 260.4 + gap
ax.add_patch(Rectangle(P(-300, yw + 25), 25, 600, fc='#d9d9d9', ec='none'))
ax.plot([-yw, -yw], [-300, 300], color=DARK, lw=1.0)
ax.annotate('', xy=P(0, yw), xytext=P(0, 260.4), arrowprops=dict(arrowstyle='->', color=C1, lw=1.2))
ax.annotate('gap', xy=P(5, 275), xytext=P(70, 330), fontsize=7, color=C1, ha='center', arrowprops=dict(arrowstyle='-', color=C1, lw=0.6))
ax.annotate('', xy=(0, 150), xytext=(0, 60), arrowprops=dict(arrowstyle='->', color='#555', lw=0.8))
ax.text(8, 150, 'x (forward)', fontsize=6.5, va='top')
ax.text(-yw - 30, 250, 'wall', fontsize=7, rotation=90, ha='center', va='top')
ax.set_xlim(-yw - 40, 290); ax.set_ylim(-300, 300)
ax.set_title('probe L (leg L2, top view)', loc='left', fontsize=8.5)
fig.text(0.115, 0.91, '(a)', fontsize=9.5, fontweight='bold')
# (b) ext vs gap
ax = fig.add_subplot(gs[1])
bc = b[b.contact == 1]; bm_ = b[b.contact == 0]
p = np.polyfit(bc.true_gap, bc.ext, 1); r = bc.ext - np.polyval(p, bc.true_gap)
ax.scatter(bc.true_gap - 1.2, bc.ext, s=16, color=C1, label='300 mA, 3 frames', edgecolor='white', linewidth=0.5, zorder=3)
ax.scatter(bm_.true_gap - 1.2, bm_.ext, s=22, marker='x', color=C8, label='missed (reached 80 mm)', zorder=3, linewidth=1.0)
ax.scatter(c.true_gap + 1.2, c.ext, s=16, marker='s', color=C2, label='150 mA, 2 frames', edgecolor='white', linewidth=0.5, zorder=3)
gg = np.array([-3, 65]); ax.plot(gg, np.polyval(p, gg), color=C1, lw=0.9)
ax.text(-2, 82, f'ext = {p[0]:.3f}·gap + {p[1]:.1f}\nσ = {r.std(ddof=2):.1f} mm (300 mA, n = {len(bc)})', fontsize=7, va='top')
ax.set_xlabel('true gap (mm, spacer blocks)'); ax.set_ylabel('leg extension at contact, ext (mm)')
ax.set_xlim(-5, 66); ax.set_ylim(10, 85)
ax.legend(loc='lower right', handletextpad=0.2, fontsize=6.8)
panel(ax, 'b', x=-0.22)
# (c) current rise
ax = fig.add_subplot(gs[2])
sets = [('no\nwall', (a.peak - a.base).values, GRAY), ('wall,\n300', (bc.peak - bc.base).values, C1),
        ('wall,\n150', (c.peak - c.base).values, C2)]
for i, (nm, v, col) in enumerate(sets):
    jit = np.linspace(-0.15, 0.15, len(v))
    ax.scatter(i + jit, v, s=14, color=col, edgecolor='white', linewidth=0.4, zorder=3)
ax.axhline(150, color=DARK, lw=0.7); ax.text(-0.45, 153, 'threshold 150 mA', fontsize=6.8, ha='left', va='bottom')
ax.set_xticks(range(3)); ax.set_xticklabels([s[0] for s in sets], fontsize=7)
ax.set_ylabel('peak − baseline current (mA)'); ax.set_ylim(0, 470); ax.set_xlim(-0.5, 2.5)
ax.set_xlabel('condition / threshold (mA)')
panel(ax, 'c', x=-0.3)
save(fig, 'x15_fig5_probe.png')
print('X5 fit', p, r.std(ddof=2), r.abs().max(), 'free rise', (a.peak - a.base).max())
