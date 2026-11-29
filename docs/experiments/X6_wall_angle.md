# X6 Measuring and aligning to the wall angle: standing two-point side probe (A/P)

2026-11-25 (main experiment, hot-glue toes); 2026-11-28 additional zero-point calibration (rubber toes) · raw data listed at the end

## Purpose and core conclusions

**Purpose.** To map along a wall, the robot needs to know its angle to the wall so it can align with the wall, realign after a corner and write the wall direction into the map. X6 looks for a proprioception-only way to measure this angle with an error of ≤ 3°, and measures the lateral drift of the body relative to the wall during straight walking.

**Core conclusions.**

1. **A standing two-point side probe (A/P) measures the angle.** With the robot standing still, the left middle leg L2 probes the wall once at x = +60 mm and once at x = −60 mm, giving two wall distances g_A and g_P. The angle is θ = atan2(g_A − g_P, 120 mm) − θ₀.
   - With the nose turned away from the wall (4 rounds), the error is between −1.2 and +0.8°.
   - With the nose turned toward the wall (4 rounds), the angle is systematically overestimated by about 3°, with errors between −2.1 and −4.2°.
2. **One measurement plus one gyro-closed turn is enough to align.** In 10/10 rounds the residual angle was within ±3°, RMS 1.4°, max 2.6°. A measurement takes about 10 s; a complete alignment about 25 s.
3. **The zero point θ₀ is uncertain by about 1.5°.** On 2026-11-28 the robot was placed parallel to a flat wall 3 times and measured 4 rounds each time; the reading was +0.3° ± 1.5°. Within one placement σ is only 0.5–1.0°; the difference between placements is the main error source.
4. **"Side probe → walk 100 mm → side probe again" does not work for measuring the angle.** It overestimates the true angle by 11–15°, because the body translates sideways while walking and the gyro cannot see translation.
5. **Straight walking has a systematic sideways drift.** Without compensation the robot drifts away from the wall by +18.6° / +16.8° per 100 mm walked (hot-glue toes). With an opposing lateral feed-forward stick (17.7°) this becomes −3.5° ± 3.1° (n = 8). The mean can be calibrated out, but the ±3° random part cannot; it must be corrected in closed loop by periodic side probes during wall following.

![Table 1](figures/x6_table1_summary.png)

*Table 1. Summary of X6. Error = estimate − angle set by hand.*

---

## 1 Method

### 1.1 The A/P angle primitive

![Figure 1](figures/x6_fig1_geometry.png)

*Figure 1. Geometry of the standing two-point side probe (top view; the angle is drawn as 14° for clarity). The wall is on the robot's left. θ > 0 means the nose is turned away from the wall.*

1. The other five legs stand still while L2 performs two side probes (for the side-probe primitive see [X1–X5 §1](X1-X5_baseline.md#1-platform-and-common-methods)).
2. In each probe the toe shifts by +60 mm (A) or −60 mm (P) along the body x axis while lifting, then extends along the body +y axis at 20 mm/s until it touches the wall.
3. Both probes convert ext to a wall distance with gap = (ext − 20) / 0.89, giving g_A and g_P.
4. Angle θ = atan2(g_A − g_P, 120 mm) − θ₀.

The design has three advantages:

- Both probes use the same leg, so the constant offset of the distance calibration cancels in the difference.
- The robot stands still throughout, so body translation does not enter the measurement.
- Checked with the IK: the whole path at x = ±60 mm, 50 mm lift and 0–95 mm extension stays inside the joint limits.

### 1.2 Alignment procedure (per round)

1. Set the start angle by hand, θ_set ∈ {0, ±10°, ±20°}, with the L2 toe about 20–30 mm from the wall.
2. Measure the angle with A/P, giving θ̂.
3. Turn in place by −θ̂ in closed loop on the gyro, with a 2° tolerance.
4. Measure A/P again; this reading is the residual angle after alignment.
5. One plain side probe → walk 100 mm holding the gyro heading → one more side probe. Drift angle = atan2(change in wall distance, distance walked); positive means away from the wall.

**Sample.**

- 5 start angles × 2 rounds = 10 rounds.
- The 2 rounds at 0° determine θ₀ (−0.5°); the other 8 rounds are independent validation.
- 3 additional rounds use the "walking two-point method" (§3) as a comparison.

**Ground truth.** Start angles were set by hand against floor tape. For the 2026-11-28 zero-point calibration the robot was placed parallel to the wall and the distance to the wall was measured with a ruler at the front and rear ends.

---

## 2 Results

![Figure 2](figures/x6_fig2_accuracy.png)

*Figure 2. (a) A/P estimate against the angle set by hand. Open symbols are the two 0° rounds used to set θ₀; the grey band is ±3°. (b) Estimation error per round (blue) and residual angle after alignment (orange). (c) Zero-point calibration on 2026-11-28: 3 parallel placements, 4 rounds each. Circles: A probed first; squares: P probed first; horizontal lines: mean per placement.*

**Angle accuracy.**

- Nose away from the wall (+10°, +20°): errors from −1.2 to +0.8°.
- Nose toward the wall (−10°, −20°): errors from −2.1 to −4.2°, a systematic overestimate of about 3°. In all 4 of these rounds the front probe gave g_A between −1.8 and −3.1 mm, i.e. the toe touched the wall as soon as it extended, outside the range of the X5 wall-distance calibration (0–60 mm).
- An independent check at the start of X8 on 2026-11-28: A/P read −14.3° and Sean measured 12° with a ruler, again too large by 2.3° toward the wall.

**Alignment residual.**

- All 10/10 rounds within ±3°, RMS 1.4°, max 2.6°.
- Part of the residual comes from the 2° tolerance of turn(): the actual turn fell short of the estimate by 0.4–1.5°.
- An error in the first measurement is seen by the second. If the residual exceeds 3°, the procedure adds one more turn (this never triggered in this experiment).

**Zero point and repeatability** (Figure 2c).

- The mean of the 12 readings is +0.3°, σ = 1.5°.
- σ within a placement is 0.97 / 0.62 / 0.54°; the means of the 3 placements are +0.5 / +1.8 / −1.4°.
- The means with A first and with P first differ by about 1° (−0.2° vs +0.8°).
- In every round both gaps were 1–2 mm larger than in the previous round, so probing pushes the body outward a little, but symmetrically on A and P, so the effect on the angle is small.
- Hence the uncertainty of a single angle measurement comes mainly from how the body actually sits relative to the wall, not from the probe itself. θ₀ is currently +0.3° (11-28, rubber toes); it was −0.5° with the hot-glue toes on 11-25.

**Time.** One A or P probe takes 3.2–6.7 s and A + P about 10 s; with the turn and the re-measurement, a complete alignment takes about 25 s.

## 3 Lateral drift while walking

![Figure 3](figures/x6_fig3_walk_drift.png)

*Figure 3. (a) Angle measured by "side probe → walk 100 mm straight → side probe again" (orange, 3 rounds) and the standing A/P of the same day (blue). (b) Drift angle over a 100 mm straight walk: uncompensated (the two 0° rounds) and with a 17.7° lateral feed-forward (the other 8 rounds). The grey band is ±3°.*

- **The walking two-point method fails.** With the robot set at 10° it measured 21.8° and 25.2°; set at 0° it measured 13.5°. The following causes were ruled out one by one:
  - At the start of every probe the L2 joints return to (0, 30°, 105°).
  - The constant in the wall-distance formula cancels in the difference.
  - In X5, five probes at the same spot differed in ext by only 1.2 mm.
  - The gyro heading did not change during the walk.

  The remaining explanation is that the body **translates**: measured with a tape, the robot was 8–9 cm farther from the wall after walking 300 mm (about 16°). The body visibly tilts (the hot glue on the toes has uneven thickness) and slides a little to the right at every step. The gyro measures rotation only and cannot see this translation.
- **Size of the drift and effect of compensation.**
  - Uncompensated: +18.6° / +16.8° (31–35 mm farther from the wall per 100 mm).
  - Compensation: while walking forward, add a lateral stick toward the wall, lx = −|ly|·tan(DRIFT_DEG), DRIFT_DEG = 17.7°. The heading is still held by the gyro.
  - With compensation, 8 rounds give −3.5° ± 3.1°, about −6 ± 5 mm per 100 mm. Subtracting the alignment residual of each round gives a mean of −3.9°; the conclusion does not change.
  - Implication: the mean (systematic drift) can be calibrated out with the feed-forward, but a random part of about ±3° (±5 mm) per 100 mm remains. Wall following therefore needs periodic side probes and a closed loop on the wall distance (as done in X8).

---

## 4 Discussion

### 4.1 Open problems

1. **Overestimate of about 3° toward the wall.** Two explanations cannot yet be separated:
   - g_A < 0 lies outside the range of the wall-distance calibration (near zero distance the toe–wall contact geometry is non-linear);
   - the hand-set angle itself is in error.

   Setting the angle precisely with a protractor, or starting the probe from a larger wall distance when facing the wall, would separate the two.
2. **The zero point varies by ±1.5° with placement.** With the same flat wall and the same code, the means of different placements differ by 3.2°. Possible causes are body tilt from unequal toe heights, backlash in each leg in stance, and local unevenness of the wall. The A/P baseline is only 120 mm, so 1 mm of gap error corresponds to 0.48°.
3. **Short baseline, narrow range.** The 120 mm baseline amplifies ±2.8 mm of wall-distance noise into about ±1.9° of angle noise (√2 × 2.8 / 120 rad). A/P is also reliable only when both gaps are ≲ 50 mm: after the ±60 mm toe shift the leg is straighter and has about 8 mm less effective range than the plain side probe. At angles > 20° the rear probe P easily runs out of range.
4. **The drift compensation was calibrated under one condition only.** The calibration used 100 mm walks at full speed with hot-glue toes. With rubber toes the best value became about 12°, and next to the start wall of the X8 course about 30° was needed (see [X8](X8_L_wall_following.md)). The feed-forward must therefore adapt online.
5. **In-place turns also translate the body.** In the walking two-point experiment a 13° turn changed the wall distance by 29 mm. After a turn the robot must probe again rather than assume the wall distance is unchanged.

### 4.2 Error sources

| Source | Affects | Magnitude |
|---|---|---|
| Wall-distance noise of a single side probe (X5: σ 2.8 mm) | θ̂ | ≈ ±1.9° |
| Body placement / stance differences | θ₀ | ±1.5° between placements |
| Extrapolating the wall-distance calibration for g < 0 | θ̂ (facing the wall) | ≈ +3° |
| 2° tolerance of turn(); overshoot or undershoot of the turn | Alignment residual | 0.4–1.5° |
| Probing pushes the body away (symmetric on both sides) | g_A, g_P | +1–2 mm per round |
| Unequal toe heights tilt the body; slip in every stance phase | Walking drift | Systematic ≈ 17°, random ≈ ±3° / 100 mm |

---

## Data and code

| Content | Result file (`code/logs/`) |
|---|---|
| Standing A/P, 0° | `x6_20261125_180043.csv` |
| Standing A/P, +10° / −10° / +20° / −20° | `x6_20261125_180532.csv` / `180747` / `181005` / `181213` |
| Walking two-point method (comparison) | `x6_20261125_173625.csv`, `x6_20261125_174232.csv` |
| Zero-point calibration (11-28) | `apcal_20261128_213728.csv` |

- Every `x6_*.csv` and `apcal_*.csv` has a 50 Hz frame log of the same name (without the prefix).
- Code: `wall_angle()` (A/P, θ₀ = `ANGLE_ZERO`) and `walk()` (`DRIFT_DEG` lateral feed-forward) in `utils/robot.py`; sides A / P of the firmware `Q` command; experiment scripts `x6_parallel.py`, `ap_cal.py`.
