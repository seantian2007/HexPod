"""X8 tables (PNG, booktabs style). Run from py/x8/."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from style import table_png  # noqa: E402

# ---- Table 1: summary
header = ['Quantity', 'n', 'Result']
rows = [
    ['full L course completed (11-28, from 16:11)', '8 runs',
     '2/8;  failures: 5 on start wall A at 161 mm (false wall end), 1 at the end of wall C'],
    ['corners classified concave / convex', '12', '12/12 correct (8 concave, 4 convex; 5 runs)'],
    ['corner angle = gyro turn + A/P residual', '12',
     '|θ| − 90°: mean |e| 3.1°, RMS 3.6°, max 7.3°  (gyro turn alone 89.2–90.3°)'],
    ['wall straightness: probe rms to the fitted line', '2 runs',
     'walls B–E 3.7–13.4 mm (16:34), 4.2–8.6 mm (22:00);  start wall A 14.5 / 30.3 mm'],
    ['map wall length, scale 0.955  (B / C / D)', '2 runs', '−12 / −19 / +7 % (16:34);   −22 / −21 / −8 % (22:00)'],
    ['map wall length, scale 1.17  (B / C / D)', '2 runs', '−4 / 0 / +53 % (16:34);   −15 / −3 / +35 % (22:00):  no single scale fits'],
    ['corner position error  (corners 2 / 3 / 4)', '2 runs', '14 / 24 / 17 cm (16:34);   26 / 31 / 35 cm (22:00)'],
    ['side gap inside the 15–40 mm band', '71 probes', '18/29, mean 32.8 mm (16:34);   29/42, mean 28.8 mm (22:00)'],
    ['lateral slip to compensate (drift + residual)', '45 intervals',
     'start wall A 32 ± 3° (n = 17, 8 runs);  walls B–D 8 ± 6° (n = 28)'],
    ['duration', '2 runs', '13.6 / 17.4 min;  55–57 % of the time probing (101 / 129 probes)'],
]
table_png('x8_table1_summary.png', header, rows, col_w=[3.2, 0.85, 5.9], align=['left', 'center', 'left'],
          group_rules=(1, 3, 7))

# ---- Table 2: every full-course attempt with the final code family
header = ['Run (11-28)', 'Battery', 'Start A/P', 'Outcome', 'Where / why']
rows = [
    ['16:11', '7.7 V', '−21.0°', 'stopped on wall C', 'corners 1–2 right; toe brushed past the end of C (gap 40 → 81), taken as drift: 4 strafes into empty space'],
    ['16:34', '7.6 V', '−3.6°', '4/4 corners', 'wall A only 161 mm before corner 1; residual slip on A 22° (feed-forward 9°)'],
    ['18:37', '7.1 V', '+9.4°', 'false wall end on A', 'residual slip 21°, 17° per interval (feed-forward 9–15°); gap 29 → 63 mm in 108 mm'],
    ['20:57', '7.6 V', '−11.6°', 'false wall end on A', 'residual slip 28°, 20° (feed-forward 9°); gap 32 → 72 mm'],
    ['21:04', '7.6 V', '−22.4°', 'false wall end on A', 'residual slip 28°, 22° (feed-forward 9°); gap 34 → 78 mm'],
    ['21:16', '7.5 V', '−9.4°', 'false wall end on A', 'residual slip 24°, 22° (feed-forward 9°); gap 22 → 66 mm'],
    ['21:47', '7.4 V', '−14.3°', 'false wall end on A', 'residual slip 27°, 17° (feed-forward 12°); gap 32 → 63 mm  (start angle: ruler 12°)'],
    ['22:00', '7.3 V', '−9.8°', '4/4 corners', 'feed-forward adapted 12 → 30° over 5 side probes; residual slip on A ≤ 6° after the first update'],
]
table_png('x8_table2_attempts.png', header, rows, col_w=[0.85, 0.7, 0.8, 1.45, 6.6],
          align=['center', 'center', 'center', 'left', 'left'], fontsize=8.0,
          notes=['"False wall end": the side gap grew by > 30 mm between two side probes; the JUMP_GAP rule reads this as the toe '
                 'brushing past a wall end; the sweep then found no end.',
                 'Feed-forward = drift_deg in force; residual slip = atan(gap change / distance walked) between two side probes.'])

# ---- Table 3: countermeasures against toe slip / uneven body
header = ['Countermeasure', 'Targets', 'Evidence (X8)', 'Verdict']
rows = [
    ['gyro heading hold on wall_yaw\n(every walk and strafe)', 'rotation from slip,\nturn error',
     'corner turns 89.2–90.3° (12/12); heading on each wall\nstays within ±1° of wall_yaw (22:00)', 'works; blind to translation'],
    ['adaptive lateral feed-forward\ndrift += 0.6 · slip, clamp 6–30°', 'mean sideways slip\n(site / heading specific)',
     'start wall: 0/5 passed with the old version (inactive in 4, gain 0.3 in 1);\n22:00: residual 19° → ≤ 6° after 1 update, run passed. Needed: A 32°, B–D 8°',
     'works for the mean;\nn = 1 pass; cap reached'],
    ['side-gap closed loop (keep_gap)\nstrafe 0.7 · error, 20–40 mm, ≤ 3 tries', 'residual lateral error',
     '62–69 % of side readings in 15–40 mm; no wall lost in the 2 passes.\nA 20 mm strafe moved 24–36 mm (walls B–D) or 14–21 mm (A)',
     'works; oscillates 5 ↔ 48 mm'],
    ['slow A/P, re-measure if |θ| > 4°,\nθ₀ re-zeroed, start check', 'wall angle error',
     'corner angle RMS 3.6° (12); start A/P 3.6–22.4° on a hand-placed robot,\nonly 1 ruler check (14.3 vs 12°)',
     'adequate for corners;\nstart reading unverified'],
    ['TURN_SHIFT_R feed-forward\n(−37.5, −50) mm per 90° right turn', 'body translation\nduring a turn',
     'right turn residual (0, −40) mm in 2/2 trials (vs ≈ (−38, −50) without);\nleft turns inconsistent, not compensated',
     'partial'],
    ['front-hit confirmation\n(second, slow probe)', 'false front contacts\n(current noise)',
     '8/8 front contacts were real walls; no hit was rejected in these logs,\nso the benefit is not shown here; costs one probe per hit', 'cheap insurance,\nunproven'],
    ['wall-end rules: JUMP_GAP 30, FAR_GAP 60,\nCLOSE_GAP 45; sweep S for the end', 'toe brushing past an end;\nsearching into empty space',
     'fixed the 16:11 failure; convex corners 4/4; but JUMP_GAP turned large slip\n(gap +32 … +44 mm per 108 mm) into 5 false wall ends',
     'double-edged'],
]
table_png('x8_table3_countermeasures.png', header, rows, col_w=[2.75, 1.75, 5.0, 1.65],
          align=['left', 'left', 'left', 'left'], fontsize=7.6, row_h=0.46)
