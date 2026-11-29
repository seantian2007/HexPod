from style import table_png
header = ['Quantity', 'n', 'Result', 'Target', 'Verdict']
rows = [
 ['A/P angle estimate, nose away from wall', '4', 'error −1.2 … +0.8°', '≤ 3°', 'pass'],
 ['A/P angle estimate, nose toward wall', '4', 'error −2.1 … −4.2° (over-estimates by ≈3°)', '≤ 3°', 'marginal'],
 ['residual after one gyro-closed-loop turn', '10', '10/10 within ±3°; RMS 1.4°, max 2.6°', '≤ 3°', 'pass'],
 ['zero offset θ₀ on a flat wall (11-28)', '12', '+0.3° ± 1.5° (between placements); within placement σ 0.5–1.0°', '—', '—'],
 ['time per measurement', '24', 'one probe 3.2–6.7 s; A+P ≈ 10 s; full alignment ≈ 25 s', '—', '—'],
 ['two probes with a 100 mm walk in between', '3', 'over-estimates by +11 … +15°', '≤ 3°', 'fail'],
 ['lateral drift while walking 100 mm, raw', '2', '+18.6°, +16.8° (away from wall)', '—', '—'],
 ['lateral drift, feed-forward stick 17.7°', '8', '−3.5° ± 3.1°', '|mean| ≤ 3°', 'marginal'],
]
table_png('x6_table1_summary.png', header, rows, col_w=[2.75, 0.35, 3.75, 0.85, 0.75],
          align=['left', 'center', 'left', 'center', 'center'], group_rules=(3, 5))
