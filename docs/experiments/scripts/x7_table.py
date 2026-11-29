from style import table_png
header = ['Quantity', 'n', 'Result']
rows = [
 ['height bracket [lo, hi) contains the true height', '12', '12/12 correct (no wall; 20, 55, 80 mm walls ×3; 100 mm box ×2); 0 wrong'],
 ['refusal when the wall is out of reach', '1', 'correct "no answer" (box ~43 mm away, levels ≥ 100 mm not tried)'],
 ['leg sag (command − true height)', '3 walls', '22.5 ± 2.5 mm @ 20 mm;  7.5 ± 2.5 mm @ 55 mm;  5 ± 5 mm @ 100 mm'],
 ['highest height calibrated / on the ladder', '—', '100 mm measured;  120 mm level (extrapolated);  firmware lift cap 150 (≈ 148 mm, untested)'],
 ['answerable wall gap', '—', 'h ≤ 50 mm: 0–73 mm;  60–100 mm: ≈ 0–45 mm;  120 mm: 10–43 mm (IK reach + margins)'],
 ['contact ext creep per higher level (same wall)', '9 runs', '+2.1 … +5.5 mm per level (mean 3.7)'],
 ['time', '—', 'probe ≤ 50 mm: 4.6–6.3 s;  shifted probe: 8.2–10.2 s;  7-level ladder ≈ 51 s'],
]
table_png('x7_table1_summary.png', header, rows, col_w=[3.0, 0.7, 6.1], align=['left', 'center', 'left'], group_rules=(2, 5))
