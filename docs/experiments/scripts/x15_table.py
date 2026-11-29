from style import table_png
header = ['Exp.', 'Quantity', 'Trials', 'Result', 'Target', 'Verdict']
rows = [
 ['X1', 'gyro bias at rest', '1 × 5.4 min', 'bias 0.698 °/s (σ 0.089); +0.011 °/s drift in 5 min', '—', '—'],
 ['', 'heading drift, 5 min', '', 'raw 226° · fixed bias 3.5° · re-estimated 0.65°', '≤ 2°', 'pass*'],
 ['X2', 'heading, 4 turns in place', '1 CW + 1 CCW', 'gyro +0.3% / +0.2%  (≤ 1.2° per turn)', '≤ 5° / turn', 'pass'],
 ['', '', '', 'gait-model command +27% / +24%  (real/cmd 0.79 / 0.81)', '', 'fail'],
 ['X3', 'straight-walk distance', '11 (30/50/100 cm)', 'real = 0.845 × cmd; ratio σ 0.015; range 0.82–0.87', '≤ 10%', 'pass†'],
 ['X4', 'collision while walking', '11 hits, 120 free', 'detected 6/11; false alarms 0/120 half-cycles', 'all hits, 0 false', 'fail'],
 ['X5', 'side probe L, detection', '30 + 5 free-air', '29/30 walls (miss = max-reach limit); 0/5 false', '≥ 95%', 'pass'],
 ['', 'side probe L, distance', '19', 'ext = 0.891·gap + 20.5 mm; residual σ 2.8 mm, max 5.7', '± 10 mm', 'pass'],
]
table_png('x15_table1_summary.png', header, rows,
          col_w=[0.45, 1.65, 1.3, 3.45, 0.95, 0.6],
          align=['left', 'left', 'left', 'left', 'center', 'center'],
          group_rules=(2, 4, 5, 6),
          notes=['* with zero-velocity bias re-estimation at every stop (now in firmware); a single start-up bias fails (3.5°).',
                 '† after multiplying by the calibrated scale; the scale depends on toe material and floor (see X3, X8).'])
