import os, sys, numpy as np, pandas as pd
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from style import *
sys.path.insert(0, CODE)
from utils import robot as R

def rd(f): return pd.read_csv(os.path.join(LOGS, f))

# ---------- Fig 1: sag calibration ----------
raws = [('x7_20261125_184201.csv', 20, None), ('x7_20261125_184909.csv', 55, None), ('x7_20261125_191318.csv', 100, [1, 2])]
fig, axs = plt.subplots(1, 2, figsize=(6.6, 2.7), gridspec_kw=dict(width_ratios=[1.2, 1], wspace=0.38))
ax = axs[0]
for f, h, rounds in raws:
    d = rd(f)
    if rounds: d = d[d['round'].isin(rounds)]
    for _, r in d.iterrows():
        jit = (r['round'] - 1.5) * 1.6
        if r.contact:
            ax.scatter(h + jit, r.probe_h, s=18, color=C1, zorder=3, edgecolor='white', linewidth=0.4)
        else:
            ax.scatter(h + jit, r.probe_h, s=18, facecolor='white', edgecolor=GRAY, linewidth=0.9, zorder=3)
hh = np.linspace(0, 125, 200)
ax.plot(hh, [R.lift_for(x) for x in hh], color=C2, lw=1.2)
ax.scatter([p[0] for p in R.HEIGHT_CAL], [p[1] for p in R.HEIGHT_CAL], marker='D', s=26, color=C2, zorder=4)
ax.plot([0, 130], [0, 130], color=GRAY, lw=0.8)
ax.set_xlabel('wall height h (mm)'); ax.set_ylabel('commanded toe lift (mm)')
ax.set_xlim(0, 125); ax.set_ylim(0, 135)
ax.legend([Line2D([], [], marker='o', lw=0, color=C1), Line2D([], [], marker='o', lw=0, markerfacecolor='white', markeredgecolor=GRAY),
           Line2D([], [], marker='D', lw=0, color=C2), Line2D([], [], color=C2, lw=1.2), Line2D([], [], color=GRAY, lw=0.8)],
          ['touched the wall', 'cleared the wall', 'calibration point (midpoint)', 'lift_for(h), piecewise linear', 'command = height (no sag)'],
          loc='upper left', fontsize=6.8, handletextpad=0.2)
panel(ax, 'a', x=-0.2)
ax = axs[1]
cal = np.array(R.HEIGHT_CAL)
sag = cal[:, 1] - cal[:, 0]
ax.bar(range(3), sag, width=0.5, color=C1)
for i, s in enumerate(sag):
    ax.text(i, s + 0.6, f'{s:.1f} ± {(2.5 if i < 2 else 5.0):.1f}', ha='center', fontsize=7)
ax.set_xticks(range(3)); ax.set_xticklabels(['20 mm', '55 mm', '100 mm\n(body shifted)'], fontsize=7.5)
ax.set_ylabel('sag = command − true (mm)'); ax.set_ylim(0, 27); ax.grid(axis='x', visible=False)
panel(ax, 'b', x=-0.25)
save(fig, 'x7_fig1_sag.png')

# ---------- validation ----------
val = [('x7_20261125_183624.csv', 'no wall'), ('x7_20261125_185414.csv', '20'), ('x7_20261125_185228.csv', '55'),
       ('x7_20261125_185600.csv', '80'), ('x7_20261127_151045.csv', '100')]
rows = []
for f, lab in val:
    d = rd(f)
    for rnd, g in d.groupby('round'):
        r0 = g.iloc[0]
        rows.append(dict(file=f, lab=lab, true=r0.true_h, lo=r0.lo, hi=r0.hi, ok=r0.ok, rnd=rnd,
                         levels=g.probe_h.tolist(), exts=g.ext.tolist(), contacts=g.contact.tolist()))
V = pd.DataFrame(rows)
print(V[['lab', 'true', 'lo', 'hi', 'ok']])
fig, ax = plt.subplots(figsize=(5.6, 2.7))
x = 0; ticks = []; tl = []
for lab, g in V.groupby('lab', sort=False):
    xs = []
    for _, r in g.iterrows():
        hi = r.hi if not np.isnan(r.hi) else 140
        col = C1 if r.ok == 1 else C2
        ax.plot([x, x], [r.lo, hi], color=col, lw=5, solid_capstyle='butt', alpha=0.85)
        if np.isnan(r.hi):
            ax.annotate('', xy=(x, 146), xytext=(x, 136), arrowprops=dict(arrowstyle='->', color=col, lw=1.0))
        if r.ok == -1:
            ax.annotate('refused: wall out of\nreach above 80 mm', xy=(x + 0.1, 125), xytext=(x + 1.6, 128), fontsize=6.3, color=C2, va='center', arrowprops=dict(arrowstyle='-', color=C2, lw=0.6))
        tv = r.true if lab != 'no wall' else 0
        ax.plot([x - 0.3, x + 0.3], [tv, tv], color=DARK, lw=1.4)
        xs.append(x); x += 1
    ticks.append(np.mean(xs)); tl.append(lab if lab == 'no wall' else f'{lab} mm'); x += 0.8
ax.set_xticks(ticks); ax.set_xticklabels(tl)
ax.set_xlabel('true wall height (each bar = one run)'); ax.set_ylabel('toe height (mm)')
ax.set_ylim(-5, 150); ax.set_yticks([0, 15, 30, 45, 60, 80, 100, 120]); ax.set_xlim(-0.7, x + 1.5)
ax.grid(axis='x', visible=False)
ax.legend([Line2D([], [], color=C1, lw=5), Line2D([], [], color=C2, lw=5), Line2D([], [], color=DARK, lw=1.4)],
          ['reported bracket [lo, hi)', 'no answer (lo only)', 'true height'], loc='upper left', fontsize=6.8)
save(fig, 'x7_fig2_validation.png')

# ---------- Fig 3: reach window + creep ----------
fig, axs = plt.subplots(1, 2, figsize=(6.8, 2.7), gridspec_kw=dict(wspace=0.38))
ax = axs[0]
hh = np.linspace(0, 147, 300); gmin = []; gmax = []
for h in hh:
    lift = R.lift_for(h); emin, emax = R.probe_reach(lift)
    gmin.append(max((emin + R.REACH_MARGIN - R.PROBE_OFFSET) / R.PROBE_SLOPE, 0)); gmax.append((emax - 10 - R.PROBE_OFFSET) / R.PROBE_SLOPE)
gmin = np.array(gmin); gmax = np.array(gmax)
ax.fill_between(hh, gmin, gmax, color=C1, alpha=0.18, lw=0)
ax.plot(hh, gmax, color=C1, lw=1.0); ax.plot(hh, gmin, color=C1, lw=1.0)
hs = R.lift_for(60)
ax.axvspan(100, 147, color=BAND, zorder=0, lw=0)
ax.text(124, 70, 'extrapolated\n(> 100 mm)', fontsize=6.8, ha='center', color='#666')
hsh = 20 + (60 - 42.5) / ((62.5 - 42.5) / 35)
ax.axvline(hsh, color=GRAY, lw=0.7)
ax.text(hsh + 2, 55, '← body shifted\n   30 mm right', fontsize=6.8, ha='left', color='#555')
ax.text(20, 30, 'probe can\nanswer', fontsize=7, color=C1, ha='center')
ax.set_xlabel('toe height h (mm)'); ax.set_ylabel('wall gap g (mm)')
ax.set_xlim(0, 147); ax.set_ylim(0, 80)
panel(ax, 'a', x=-0.2)
ax = axs[1]
for _, r in V[V.lab != 'no wall'].iterrows():
    e = np.array(r.exts); c = np.array(r.contacts) == 1
    lv = np.array(r.levels)[c]; ee = e[c]
    col = {'20': C3, '55': C4, '80': C2, '100': C1}[r.lab]
    ax.plot(lv, ee - ee[0], color=col, lw=1.0, marker='o', markersize=3)
ax.set_xlabel('toe height of probe (mm)'); ax.set_ylabel('ext − ext at 15 mm (mm)')
ax.legend([Line2D([], [], color=c, marker='o', markersize=3) for c in [C4, C2, C1]], ['55 mm wall', '80 mm wall', '100 mm box'],
          fontsize=6.8, loc='upper left')
panel(ax, 'b', x=-0.2)
save(fig, 'x7_fig3_reach_creep.png')
slopes = []
for _, r in V[V.lab != 'no wall'].iterrows():
    e = np.array(r.exts); c = np.array(r.contacts) == 1
    if c.sum() >= 2: slopes.append((e[c][-1] - e[c][0]) / (c.sum() - 1))
print('creep per level', np.round(slopes, 1), np.mean(slopes))
print('gap window at 15,60,80,100,120:', [(h, round(float(np.interp(h, hh, gmin)), 1), round(float(np.interp(h, hh, gmax)), 1)) for h in [15, 45, 60, 80, 100, 120, 147]])
print('lift_for', [(h, round(R.lift_for(h), 1)) for h in [0, 15, 30, 45, 60, 80, 100, 120]], 'inv 150', 100 + (150 - 105) / ((105 - 62.5) / 45))

# ---------- Fig 4: one high probe ----------
d = rd('20261127_151045.csv'); t = (d.t_ms - d.t_ms.iloc[0]) / 1000
m = (t > 154.5) & (t < 173.4); s = d[m]; ts = t[m]
fig, axs = plt.subplots(2, 1, figsize=(6.4, 3.2), sharex=True, gridspec_kw=dict(hspace=0.15, height_ratios=[1.3, 1]))
names = {5: 'shift', 1: 'lift', 2: 'extend', 3: 'retract', 4: 'lower', 6: 'unshift'}
for ax in axs:
    ph = s.probe.values; k = 0
    while k < len(ph):
        j = k
        while j < len(ph) and ph[j] == ph[k]: j += 1
        if ph[k] == 2: ax.axvspan(ts.iloc[k], ts.iloc[j - 1], color=C1, alpha=0.10, lw=0)
        if ax is axs[0] and ph[k] in names and j - k > 15:
            ax.text((ts.iloc[k] + ts.iloc[j - 1]) / 2, 1.36 if ph[k] in (5, 2, 4) else 1.28, names[ph[k]], fontsize=6.3, ha='center', color='#555')
        k = j
bins = (ts // 0.1).astype(int)
env = s.groupby(bins.values).i_mA.max()
axs[0].plot(env.index * 0.1, env.values / 1000, color=GRAY, lw=0.9)
for t0, t1, lab in [(154.6, 163.9, 'h = 100 mm: contact, ext 57.9'), (164.0, 174.2, 'h = 120 mm: no contact (ext to max 68)')]:
    seg = s[(ts >= t0) & (ts <= t1) & (s.probe == 2)]
    base = seg.i_mA.iloc[:10].mean()
    tt = t[seg.index]
    axs[0].plot([tt.iloc[0], tt.iloc[-1]], [(base + 150) / 1000] * 2, color=C8, lw=0.9)
axs[0].text(158.9, 0.93, 'baseline + 150 mA', fontsize=6.5, color=C8)
axs[0].set_ylabel('total current (A)'); axs[0].set_ylim(0.5, 1.42)
axs[1].plot(ts, s.probe_ext, color=C1, lw=1.2)
axs[1].set_ylabel('ext (mm)'); axs[1].set_xlabel('time (s)')
axs[1].text(157.2, 60, 'h = 100: contact at ext 57.9', fontsize=6.8)
axs[1].text(166.5, 70, 'h = 120: no contact, ext up to the 68 mm limit', fontsize=6.8)
axs[1].set_ylim(0, 80)
save(fig, 'x7_fig4_high_probe.png')
