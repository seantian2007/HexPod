import os, numpy as np, pandas as pd
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle, Arc
from style import *

def rd(f): return pd.read_csv(os.path.join(LOGS, f))

# ---------- Fig 1: A/P geometry ----------
def body_to_plot(x, y, th, c=(0, 0)):
    # body frame (x fwd, y left), body rotated by -th (nose turned right = away from left wall)
    a = -np.deg2rad(th)
    X = x * np.cos(a) - y * np.sin(a); Y = x * np.sin(a) + y * np.cos(a)
    return (-Y + c[0], X + c[1])          # plot: left = +y, up = +x

def draw_robot(ax, th, show_ap=True, lab=True):
    R = 98.4; ang = np.deg2rad([30, 90, 150, 210, 270, 330])
    hexp = [body_to_plot(R * np.cos(a), R * np.sin(a), th) for a in ang]
    ax.add_patch(Polygon(hexp, closed=True, fc='#f2f2f2', ec=DARK, lw=0.8))
    for k, a in enumerate(ang):
        if k == 1: continue
        p0 = body_to_plot(R * np.cos(a), R * np.sin(a), th); p1 = body_to_plot(260.4 * np.cos(a), 260.4 * np.sin(a), th)
        ax.plot(*zip(p0, p1), color='#b5b5b5', lw=1.0)
        ax.scatter(*p1, s=8, color='#b5b5b5', zorder=3)
    c2 = body_to_plot(0, R, th)
    return c2

TH = 14.0; YW = 300.0       # wall at body-frame distance; plot wall x = -YW
fig, axs = plt.subplots(1, 2, figsize=(6.6, 3.3), gridspec_kw=dict(width_ratios=[1.15, 1], wspace=0.1))
ax = axs[0]; ax.set_aspect('equal'); ax.axis('off')
c2 = draw_robot(ax, TH)
ax.add_patch(Rectangle((-YW - 22, -330), 22, 660, fc='#d9d9d9', ec='none'))
ax.plot([-YW, -YW], [-330, 330], color=DARK, lw=1.0)
for dx, nm, col in [(60, 'A', C1), (-60, 'P', C2)]:
    toe = body_to_plot(dx, 260.4, TH)
    ax.plot(*zip(c2, toe), color=col, lw=1.2)
    ax.scatter(*toe, s=14, color=col, zorder=4)
    # extend along body +y until wall: plot x = -YW
    a = -np.deg2rad(TH); ux, uy = -np.cos(a), -np.sin(a)    # body +y in plot coords
    ux, uy = body_to_plot(0, 1, TH); ux, uy = ux - 0, uy - 0
    o = body_to_plot(0, 0, TH); ux -= o[0]; uy -= o[1]
    s = (-YW - toe[0]) / ux; hit = (toe[0] + s * ux, toe[1] + s * uy)
    ax.annotate('', xy=hit, xytext=toe, arrowprops=dict(arrowstyle='->', color=col, lw=1.1))
    ax.text((toe[0] + hit[0]) / 2, (toe[1] + hit[1]) / 2 + 14, f'$g_{nm}$', color=col, fontsize=9, ha='center')
    ax.text(toe[0] + 4, toe[1] + (14 if nm == 'A' else -10), f'toe {nm} (x = {dx:+d} mm)', fontsize=6.5, color=col, va='bottom' if nm == 'A' else 'top')
# heading arrow + angle
o = body_to_plot(0, 0, TH); f = body_to_plot(150, 0, TH)
ax.annotate('', xy=f, xytext=o, arrowprops=dict(arrowstyle='->', color=DARK, lw=1.0))
ax.text(f[0] + 6, f[1] + 4, 'heading', fontsize=7)
ax.plot([0, 0], [0, 165], color=GRAY, lw=0.7, ls=(0, (3, 2)))
ax.add_patch(Arc((0, 0), 210, 210, theta1=90 - TH, theta2=90, color=DARK, lw=0.8))
ax.text(-18, 128, 'θ', fontsize=10, ha='center')
ax.text(-YW - 12, 320, 'wall', rotation=90, fontsize=7.5, ha='center', va='top')
ax.set_xlim(-YW - 30, 280); ax.set_ylim(-320, 330)
ax.set_title('static two-point probe (A/P), top view', loc='left', fontsize=8.5)

ax = axs[1]; ax.axis('off')
txt = ('Leg L2 probes twice while the other\nfive legs stand still:\n\n'
       '  A: toe shifted +60 mm along x, then\n      extended along +y until contact\n'
       '  P: same with −60 mm\n\n'
       r'  $\theta = \mathrm{atan2}(g_A - g_P,\ 120\,\mathrm{mm}) - \theta_0$' '\n\n'
       '  θ > 0: nose pointing away from the wall\n'
       '  θ₀ (ANGLE_ZERO): reading when truly\n      parallel, calibrated on a flat wall\n\n'
       '  Both gaps come from the same leg, so the\n  constant offset of gap(ext) cancels.\n'
       '  Body translation between A and P\n  does not enter (robot stands still).')
ax.text(0.0, 0.95, txt, fontsize=7.4, va='top', ha='left', family='DejaVu Sans', linespacing=1.3)
save(fig, 'x6_fig1_geometry.png')

# ---------- data ----------
files = ['x6_20261125_180043.csv', 'x6_20261125_180532.csv', 'x6_20261125_180747.csv', 'x6_20261125_181005.csv', 'x6_20261125_181213.csv']
D = pd.concat([rd(f) for f in files], ignore_index=True)
D.loc[D.true0 == 0, 'est'] = D.loc[D.true0 == 0, 'est'] + 0.5   # theta0 = -0.5 was set from these two rounds
D['err'] = D.est - D.true0
cal = (D.true0 == 0).values
print(D[['true0', 'gap_a', 'gap_p', 'est', 'turned', 'residual', 'slip', 'err']])
print('residual |max|', D.residual.abs().max(), 'rms', np.sqrt((D.residual ** 2).mean()))
comp = D[D.true0 != 0]; unc = D[D.true0 == 0]
print('slip unc', unc.slip.tolist(), 'comp mean', comp.slip.mean(), 'std', comp.slip.std(ddof=1), 'n', len(comp))
print('slip comp minus residual mean', (comp.slip - comp.residual).mean())
A = rd('apcal_20261128_213728.csv')
print('apcal mean', A.err_deg.mean(), 'std', A.err_deg.std(ddof=1), A.groupby('trial').err_deg.mean().round(2).tolist(),
      A.groupby('order').err_deg.mean().round(2).to_dict(), 'within-placement std', A.groupby('trial').err_deg.std(ddof=1).round(2).tolist())

# ---------- Fig 2: accuracy ----------
fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.5), gridspec_kw=dict(width_ratios=[1.05, 1.15, 1.0], wspace=0.45))
ax = axs[0]
xx = np.array([-27, 27]); ax.plot(xx, xx, color=GRAY, lw=0.8)
ax.fill_between(xx, xx - 3, xx + 3, color=BAND, zorder=0, lw=0)
j = np.tile([-0.8, 0.8], 5)
ax.scatter((D.true0 + j)[~cal], D.est[~cal], s=20, color=C1, edgecolor='white', linewidth=0.5, zorder=3, label='validation (n = 8)')
ax.scatter((D.true0 + j)[cal], D.est[cal], s=20, facecolor='white', edgecolor=C1, linewidth=1.0, zorder=3, label='sets θ₀ (n = 2)')
ax.legend(loc='lower right', fontsize=6.5, handletextpad=0.1)
ax.set_xlabel('set angle (deg, hand-placed)'); ax.set_ylabel('A/P estimate (deg)')
ax.set_xlim(-27, 27); ax.set_ylim(-27, 27); ax.set_aspect('equal')
ax.text(-25, 22, 'identity ± 3°', fontsize=7, color='#666')
ax.set_xticks([-20, -10, 0, 10, 20]); ax.set_yticks([-20, -10, 0, 10, 20])
panel(ax, 'a', x=-0.3)
ax = axs[1]
for k, (_, r) in enumerate(D.iterrows()):
    pass
labels = []
xs = np.array([0, 0.5, 1.5, 2, 3, 3.5, 4.5, 5, 6, 6.5])
ax.axhspan(-3, 3, color=BAND, zorder=0)
ax.scatter(xs[~cal], D.err[~cal], s=18, color=C1, label='estimate − set', zorder=3, edgecolor='white', linewidth=0.5)
ax.scatter(xs[cal], D.err[cal], s=18, facecolor='white', edgecolor=C1, linewidth=1.0, zorder=3)
ax.scatter(xs, D.residual, s=22, marker='D', color=C2, label='residual after turn', zorder=3, edgecolor='white', linewidth=0.5)
ax.axhline(0, color=GRAY, lw=0.7)
ax.set_xticks([0.25, 1.75, 3.25, 4.75, 6.25]); ax.set_xticklabels(['0', '+10', '−10', '+20', '−20'])
ax.set_xlabel('set angle of each round (deg)'); ax.set_ylabel('error (deg)'); ax.set_ylim(-5, 4.2)
ax.legend(loc='lower left', handletextpad=0.2, fontsize=6.8)
ax.text(6.7, 3.9, f'residual: 10/10 within ±3°\nRMS {np.sqrt((D.residual**2).mean()):.1f}°, max {D.residual.abs().max():.1f}°', fontsize=6.8, ha='right', va='top')
panel(ax, 'b', x=-0.22)
ax = axs[2]
cols = [C1, C2, C3]
for tr in [1, 2, 3]:
    s = A[A.trial == tr]
    for _, r in s.iterrows():
        ax.scatter(tr + (r['round'] - 2.5) * 0.09, r.err_deg, s=18, marker='o' if r.order == 'AP' else 's', color=cols[tr - 1], edgecolor='white', linewidth=0.5, zorder=3)
    ax.plot([tr - 0.25, tr + 0.25], [s.err_deg.mean()] * 2, color=DARK, lw=1.0)
ax.axhline(A.err_deg.mean(), color=GRAY, lw=0.8)
ax.text(3.45, A.err_deg.mean() + 0.12, f'mean {A.err_deg.mean():+.1f}°', fontsize=6.8, ha='right', va='bottom', color='#555')
ax.set_xticks([1, 2, 3]); ax.set_xticklabels(['1', '2', '3']); ax.set_xlim(0.5, 3.5)
ax.set_xlabel('placement (parallel, 11-28)'); ax.set_ylabel('A/P reading (deg)'); ax.set_ylim(-3, 3.2)
from matplotlib.lines import Line2D
ax.legend([Line2D([], [], marker='o', lw=0, color=GRAY), Line2D([], [], marker='s', lw=0, color=GRAY)], ['order A→P', 'order P→A'], loc='lower left', fontsize=6.8, handletextpad=0.1)
panel(ax, 'c', x=-0.3)
save(fig, 'x6_fig2_accuracy.png')

# ---------- Fig 3: why the walking two-probe fails + drift ----------
F1 = pd.concat([rd('x6_20261125_173625.csv'), rd('x6_20261125_174232.csv')], ignore_index=True)
fig, axs = plt.subplots(1, 2, figsize=(6.4, 2.5), gridspec_kw=dict(width_ratios=[1, 1.1], wspace=0.4))
ax = axs[0]
ax.plot([-2, 24], [-2, 24], color=GRAY, lw=0.8)
ax.scatter(F1.true0 + np.array([-0.6, 0.6, 0]), F1.est, s=24, color=C2, marker='s', label='walk 100 mm between probes', zorder=3, edgecolor='white', linewidth=0.5)
s = D[D.true0.isin([0, 10])]
ax.scatter(s.true0 + np.tile([-0.6, 0.6], 2), s.est, s=22, color=C1, label='static A/P (same day)', zorder=3, edgecolor='white', linewidth=0.5)
ax.set_xlim(-3, 14); ax.set_ylim(-3, 28)
ax.set_xlabel('set angle (deg)'); ax.set_ylabel('estimated angle (deg)')
ax.legend(loc='upper left', fontsize=6.8, handletextpad=0.2)
ax.text(10.9, 18.5, 'over-estimate\n+11 to +15°', fontsize=6.8, ha='center', va='top', color='#555')
panel(ax, 'a', x=-0.25)
ax = axs[1]
grp = [('no compensation', unc.slip.values, GRAY), ('lateral stick\ncomp. 17.7°', comp.slip.values, C1)]
for i, (nm, v, col) in enumerate(grp):
    jj = np.linspace(-0.12, 0.12, len(v))
    ax.scatter(i + jj, v, s=20, color=col, edgecolor='white', linewidth=0.5, zorder=3)
    ax.plot([i - 0.25, i + 0.25], [v.mean()] * 2, color=DARK, lw=1.0)
    ax.text(i + 0.3, v.mean(), f'{v.mean():+.1f}°' + (f'\n(σ {v.std(ddof=1):.1f}°)' if len(v) > 2 else ''), fontsize=6.8, va='center')
ax.axhline(0, color=GRAY, lw=0.7); ax.axhspan(-3, 3, color=BAND, zorder=0)
ax.set_xticks([0, 1]); ax.set_xticklabels([g[0] for g in grp], fontsize=7); ax.set_xlim(-0.5, 1.8)
ax.set_ylabel('drift angle over 100 mm walk (deg)\n+ = away from wall', fontsize=7.6); ax.set_ylim(-10, 22)
panel(ax, 'b', x=-0.25)
save(fig, 'x6_fig3_walk_drift.png')
