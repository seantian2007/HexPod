# X8 Following an L-shaped wall: proprioception-only wall following around two concave and two convex corners

2026-11-27 (single corner); 2026-11-28 (full L shape, rubber toes) · raw data listed at the end

## Purpose and core conclusions

**Purpose.** X8 chains the primitives of X1–X7 into one wall-following controller. The primitives are the gyro heading, side probe L, the A/P angle measurement, and two primitives new in this experiment: the front probe F and the sweep S. The robot keeps the wall on its left and, while walking, does three things:

- detects concave corners (a wall ahead) and convex corners (the wall on the left ends) on its own;
- continues along the new wall after the corner;
- draws a map of the walls from the probe contacts.

This is the smallest closed loop before full mapping. The course is an L shape formed by a room corner and a box (Figure 1); one lap passes 2 concave and then 2 convex corners.

**Core conclusions.**

1. **Corner type and corner angle are reliable.** 12 corners in 5 runs (8 concave, 4 convex) were all classified correctly. Online angle = gyro turn + A/P residual on the new wall; |θ| − 90° has a mean |e| of 3.1°, RMS 3.6°, max 7.3°. The gyro turns themselves are all within 89.2–90.3°; the error comes mainly from A/P.
2. **The full-course success rate is low: 2 of 8 complete attempts.** 5 of the 6 failures happened at the same place: 161 mm along the start wall A, the side gap grew by 32–44 mm over 108 mm of walking, and the rule "gap jump > 30 mm means a wall end" read this as the end of the wall.
3. **Lateral slip changes with location and has a large random part.** The lateral slip of each interval is inferred from the gap change between two consecutive side probes:
   - the total compensation needed (feed-forward + residual) on the start wall A is 32 ± 3° (8 runs, 17 intervals);
   - walls B–D need only 8 ± 6° (28 intervals);
   - the same straight walk on open floor needs only about 10–12°.

   On walls B–D the standard deviation of the per-interval residual is 6.3°, about ±11 mm per 100 mm. That is much larger than the ±2–4° caused by side-probe noise, so it is real random slip.
4. **An adaptive lateral feed-forward gets the robot through the start wall, but there is only one successful case.** The feed-forward angle drift is increased by 0.6 times each measured residual slip (clamped to 6–30°). In the 22:00 run on the start wall A, the first update cut the residual slip from 19° to ≤ 6°, and the run completed the course. The 5 earlier attempts at the same spot had all failed.
5. **The map gets directions right but lengths wrong.**
   - Wall straightness (rms of the side-probe points to the fitted line) is 3.7–13.4 mm on walls B–E.
   - The direction difference between adjacent walls, taken from the median gyro heading along each whole wall, has a mean |e| of 1.4°.
   - With the odometry scale 0.955 calibrated on open floor, wall lengths are off by −22% to +7% and corner positions by 14–35 cm.
   - The odometry scale measured with a ruler next to wall B is 1.15–1.18, about 20% above the open-floor 0.96. With 1.17, wall D becomes +35% / +53% instead. No single scale fits all three walls.

   Distance along the wall comes only from the commanded odometry, and this is the largest error source in the map.
6. **Time.** One lap takes 13.6 / 17.4 min, of which 55–57% is spent probing while standing: 101 / 129 probes, about 4.5 s each on average.

![Table 1](figures/x8_table1_summary.png)

*Table 1. Summary of X8. Where two values are given, they refer to the two fully successful runs: 11-28 16:34 and 22:00.*

---

## 1 Method

### 1.1 Course and ground truth

![Figure 1](figures/x8_fig1_course.png)

*Figure 1. Top view of the course (to scale). Grey: solid objects (room walls and the box). Dashed blue: nominal path of the body centre, about 285 mm from the wall (toe-circle radius 260 mm + gap 25 mm). Lower left: the robot to scale; the dashed circle is the toe circle. The lengths of walls A and E were not measured.*

- Ground truth from a tape measure: wall B 117 cm, C 71 cm, D 59 cm. Corners 1 and 2 are concave, corners 3 and 4 convex. All four corners are taken as 90°; the corner angles themselves were not measured.
- The start pose is set by hand: the body is visually parallel to wall A, with the L2 toe about 25 mm from the wall. The start position was not measured.
- Same floor throughout; battery voltage 7.1–7.7 V (see Table 2).

### 1.2 Controller

![Figure 2](figures/x8_fig2_algorithm.png)

*Figure 2. The wall-following controller (`x8_follow.py`). Top: main loop per step. Bottom: handling of a concave corner (a) and a convex corner (b). All probes are done while standing; during walking and strafing the heading is locked to wall_yaw on the gyro.*

Additional notes:

- **50 mm steps.** The front probe sees only about 55 mm ahead, so it must run after every 50 mm of walking, or L1 would hit the wall ahead.
- **Why A/P only when needed.** A/P (about 10 s each) runs only at the start, after each corner, and when the gap trend looks wrong; the rest of the time the gyro holds the heading.
- **Lateral feed-forward.** While walking, a lateral stick toward the wall is added, v_lat = −tan(drift) · v_fwd (from X6). drift starts at 9° (12° from 11-28 21:40 on). Every side probe updates drift with the residual slip (defined in §1.4).
- **Turn compensation.** After a right turn of ≥ 45°, a feed-forward displacement of (−37.5, −50) mm per 90° is walked to cancel the body translation caused by turning in place (two open-floor measurements: (−30, −55) and (−45, −45) mm). Three measured left turns pointed in inconsistent directions, so left turns are not compensated.
- **Odometry.** Distance along the wall = commanded gait odometry × ODO_SCALE. ODO_SCALE = 0.955, calibrated on 11-28 with 10 × 50 mm straight walks on open floor.

### 1.3 New primitives: front probe F and sweep S

![Figure 3](figures/x8_fig3_probes.png)

*Figure 3. (a) Front probe F: the L1 toe (225 mm ahead of the body centre) extends along +x; ext is the extension when it touches the wall ahead. (b) Calibration of F: front-wall distances 0 / 17 / 40 / 60 mm, 3 trials each; at 88 mm the toe reached the 95 mm limit without contact. (c) Sweep S: the L2 toe first moves to x = +20 mm, reaches out to the left past the old wall line, then sweeps back along −x until it touches the end face of the wall. p is how far the body centre already is past the wall end. (d) Calibration of S: wall end 0 / 20 / 55 / 70 mm behind the start of the sweep, 1 trial each.*

- **F.** Same contact rule as the side probe (current 150 mA above the baseline). Calibration: ext = gap + 27 (least-squares slope 1.003), residual σ 5.0 mm, max 9.0 mm. Usable range about 0–60 mm. Current noise occasionally causes a false contact, so every contact is confirmed by a second probe that is slow all the way and must touch within the first ext + 15 mm.
- **S.** The readings exceed the truth by +26 / +9 / +2 / +10 mm; the median, 9.5 mm, is used as the bias: p = ext − 20 − 9.5. There are only 4 points. The 26 mm excess at 0 mm may be because the wall end lay exactly at the start of the sweep. At a convex corner the robot walks forward 285 − p so that the body centre is 285 mm past the wall end before it turns left.

### 1.4 Offline analysis

**Map reconstruction.**

1. Dead reckoning: position = raw odometry (hypot) × scale; heading from the gyro; TURN_SHIFT added for right turns larger than 45°.
2. Every side-probe or A/P contact is converted to the toe position in world coordinates; points with gap > 60 mm are discarded.
3. Contacts are assigned to walls A–E by corner. Each wall's direction is the median gyro heading while probing that wall; its position is the median normal offset of its points.
4. The intersections of adjacent walls are the corner points.
5. The whole map is translated and rotated so that corner 1 is at the origin and wall B runs along +x, then compared with the tape-measure truth.

From this: wall length = distance between adjacent corner points; straightness = rms of the contacts to their own wall line.

**Residual slip.** Take two consecutive side probes with only straight walking in between (after a strafe, counting restarts from the probe that follows the strafe). Residual slip = atan(Δgap / distance walked); positive means away from the wall. "Total compensation needed" is approximated as drift + residual.

This approximation was checked on wall A in the 22:00 run: as drift rose from 12° to 29.5°, drift + residual stayed within 29.0–32.8° over the five intervals. Two readings were gap jumps caused by the toe brushing past a wall end (16:11 wall C, 16:34 wall C) and are excluded from the statistics.

**Sample.**

- 11-27: 2 single concave-corner runs, used only for the angle statistics.
- 11-28 16:11–22:00: 8 complete attempts. The code was still being adjusted between them, so they are not repetitions of one version:
  - 16:11: adaptation gain 0.5, lower limit 0°;
  - 16:34–21:47: gain 0.3, range 6–20°. Also, because no reference point was set after alignment, the adaptation never took effect on wall A in 4 of the failed runs;
  - 22:00: gain 0.6, range 6–30°.

---

## 2 Results

### 2.1 Corners

See Figure 5a and Table 1.

- All 12 corners were classified correctly.
  - Concave corners rely on the front probe: all 8 front contacts were real walls.
  - Convex corners rely on losing the side contact plus the S sweep: all 4 sweeps found the wall end, with p = 12.5 / 15.3 / 42.1 / 91.7 mm.
- Online angle error: mean +0.6° at concave corners, −2.1° at convex corners, RMS 3.6° overall. The gyro turns are all within 89.2–90.3°, while the A/P residuals on the new wall range from −7.1° to +4.9°. The online angle error is therefore essentially the difference between the A/P error on the wall before the corner and the A/P error on the wall after it. According to X6, a single A/P has σ ≈ 1.5° between placements and overestimates by about 3° when facing the wall.
- In the map, the direction differences between adjacent walls (median gyro heading along each whole wall) are −89.6 / −95.5 / +88.7 / +89.7° (16:34) and −88.2 / −90.7 / +90.9 / +90.5° (22:00); the mean |e| over the 8 corners is 1.4°.

### 2.2 Map

![Figure 4](figures/x8_fig4_maps.png)

*Figure 4. Offline reconstructed maps of the two fully successful runs (odometry scale 0.955), aligned to corner 1 and wall B. Thick grey lines: tape-measure truth. Black lines: fitted walls. Coloured dots: side-probe and A/P contacts. Triangles: front-probe contacts. Red arrows point from the true corner to the map corner.*

![Figure 5](figures/x8_fig5_accuracy.png)

*Figure 5. (a) Online angle error at the 12 corners; horizontal lines are group means, colours indicate the run. (b) Map wall-length error. Filled: scale 0.955 (open-floor calibration); open: 1.17 (calibrated next to wall B). (c) Corner position error; filled and open as in (b).*

- **Straightness.** Walls B–E: 3.7–13.4 mm (16:34) and 4.2–8.6 mm (22:00). The start wall A: 14.5 / 30.3 mm, because that is where strafing and slip were greatest.
- **Wall length.** With scale 0.955: B −12 / −22%, C −19 / −21%, D +7 / −8%. With scale 1.17: B −4 / −15%, C 0 / −3%, D +53 / +35%. B and C need a large scale, D a small one. A large part of D's odometry comes from the convex-corner manoeuvre: 193–276 mm forward after the S sweep, then 380 mm forward after the turn. The scale of these long walks may differ from that of the 50 mm steps along a wall, but it has not been measured separately.
- **Corner position.** With scale 0.955: 14 / 24 / 17 cm (16:34) and 26 / 31 / 35 cm (22:00). The error lies almost entirely along the wall; the normal position is measured directly by the side probes and is essentially correct.

### 2.3 Wall-following control

![Figure 6](figures/x8_fig6_trace.png)

*Figure 6. Control signals of the 22:00 run. (a) Side gap. Filled dots: first side probe of each step; open dots: re-probes after a strafe; arrows connect the two readings before and after the same correction. The grey band is the 15–40 mm holding band. The first side probe after each corner is not in the step log, so that point is missing. (b) Orange line: feed-forward drift (commanded); blue dots: residual slip measured by the next side probe, positive = away from the wall.*

- **Share of gaps inside the 15–40 mm band.** 18/29, mean 32.8 mm (16:34); 29/42, mean 28.8 mm (22:00). Neither successful run lost the wall in the middle of a wall.
- **Strafe distance is not controllable.** A commanded 20 mm strafe actually moved 24–36 mm on walls B–D and only 14–21 mm on wall A. On wall B this produced a back-and-forth oscillation of "too close → strafe right → too far → strafe left", with the gap jumping between 5 and 48 mm (Figure 6a, 3–6 min).
- **Adaptive feed-forward.**
  - On wall A, drift rose steadily from 12° to 30° (the cap), and the residual slip fell from 19° to 2–6°.
  - On entering wall B, the residual became −13° (slipping toward the wall), and drift came down from 30° to 6° over 5 updates.
  - On wall C, the residual jumped between −18° and +9°, and drift swung between 6° and 11° with it.

### 2.4 Complete attempts and failure modes

![Table 2](figures/x8_table2_attempts.png)

*Table 2. The 8 complete attempts on 11-28. Start A/P is the reading at the start alignment; negative means the nose points toward the wall.*

- **The 5 start-wall failures followed exactly the same sequence.**
  1. After alignment the robot walked 54 mm and the gap grew by 21–29 mm, a residual slip of 21–28°, while the feed-forward was only 9–12°.
  2. A strafe pulled it back in; after another 108 mm of walking the side probe found the gap had grown by another 32–44 mm (17–22°).
  3. This exceeded the 30 mm jump threshold and was taken as the wall end. The S sweep that followed touched nothing: the toe reached only 25 mm beyond the old wall line and could not get to the wall the robot had slid away from. The program then treated the wall end as being behind the robot; the run was stopped by hand, or stopped when the front probe touched wall B while walking forward.
- **The 16:34 run succeeded because it started close to corner 1.** It walked only 161 mm along wall A before touching the wall ahead. Its first residual was 22°, as large as in the failed runs.
- **The 16:11 run stopped at the end of wall C.** The jump rule did not exist yet: L2 brushed past the wall end, the gap jumped from 40 to 81 mm, this was taken as slip, and the robot strafed toward the wall 4 times where there was no wall any more.
- **Start A/P readings.** The robot was placed "parallel" by hand, yet A/P read 3.6–22.4°. Only the 21:47 start was checked with a ruler: 12° measured, 14.3° read by A/P.

### 2.5 Odometry scale and lateral slip

![Figure 7](figures/x8_fig7_odometry_slip.png)

*Figure 7. (a) Actual distance measured with a ruler ÷ raw odometry, with the battery voltage at the time on the right. Blue: forward and backward walks on open floor; orange: forward walks next to wall B (with probing), drift 6 / 12 / 20°; grey: strafes on open floor. (b) Residual slip per interval against the feed-forward drift at the time. Green: start wall A; blue: walls B–D; both from the wall-following procedure (8 runs). Diamonds: control measurements with straight walking only, no strafing or alignment. Dashed lines: "drift + residual = constant".*

- **Odometry scale.**
  - Forward on open floor: 0.939–0.964 (n = 5).
  - Backward on open floor: 0.86–0.93.
  - Forward next to wall B: 1.146–1.184 (n = 4). The scale was the same at all three drift values (6 / 12 / 20°), so it does not depend on the lateral feed-forward.
  - Strafing: left 0.58–0.61, right 0.74–0.91.

  The battery was at 7.3–7.4 V for the open-floor tests and 7.1–7.2 V next to wall B, so location and voltage are confounded.
- **Lateral slip.**
  - The start-wall A points lie near the line "drift + residual ≈ 30°": the 17 intervals have a mean of 32°, σ 3°.
  - The wall B–D points scatter around the 8° line, σ 6°.
  - Walking straight only (no strafing, no alignment) next to the start wall gave a residual of 8.6° (feed-forward 12°), i.e. only about 21° needed in total. So at this location the wall-following procedure itself (a strafe every two steps, standing probes) adds about 10° of slip.
  - Walking straight only on open floor gave a residual of 1.3–3.1° (feed-forward 9°).

### 2.6 Time

![Figure 8](figures/x8_fig8_time.png)

*Figure 8. Time budget of the two complete runs. "Standing between commands" includes the gait settling, waiting on the Python side and computation during alignment.*

Probing takes 55–57% of the time and actual walking only 14–16%. On straight segments every 50 mm takes 12–20 s (a front probe every step, a side probe every two steps; wall B, with the most strafing, is slowest), i.e. 0.3–0.4 cm/s. Including the corners, the average over a lap is about 0.3 cm/s (the 22:00 run followed about 3 m of wall in 17.4 min).

---

## 3 Current countermeasures against toe slip and an uneven body, and their evaluation

In X6–X8, toe slip and an uneven body (unequal toe heights) show up as three kinds of error:

- **rotation**: heading error;
- **lateral translation**: drifting away from, or toward, the wall;
- **longitudinal translation**: the distance actually walked does not match the odometry.

The table below lists every countermeasure currently in use and what the X8 data say about each.

![Table 3](figures/x8_table3_countermeasures.png)

*Table 3. Countermeasures and evidence. "Needed" is drift + residual as estimated in §2.5.*

**Evaluation.**

1. **Rotation is essentially solved.** Every walk and strafe locks the heading on the gyro. The gyro turns at the 12 corners are within 0.8° of 90°, and the heading along a wall stays within ±1°. The gyro bias is re-estimated automatically while standing (X1); the direction difference between adjacent walls in the map has a mean |e| of 1.4°, and no noticeable accumulated heading drift appears in runs of over ten minutes.
2. **The mean of the lateral translation can be compensated; the random part can only be caught by the closed loop.**
   - The adaptive feed-forward can track the mean slip of a given location and heading: the start wall went from 0/5 to 1/1, but that is a single success.
   - It cannot compensate the random part, σ ≈ 6° per interval. It also integrates a very noisy quantity (adding 0.6 × each single-interval residual), so drift swings with the noise (6–11° on wall C).
   - What actually keeps the wall from being lost is the gap loop: a side probe every two steps and a strafe whenever the gap leaves 15–40 mm. Its weakness is that the strafe itself is inaccurate, moving 0.7–1.8 times the command, which causes oscillation.
3. **Some rules fix one failure and create another.** The rule "gap jump > 30 mm means a wall end" was added for the 16:11 failure of brushing past a wall end; it then fires in the same way when the robot slides out 32–44 mm per 108 mm on the start wall. A safer rule would take the current slip level into account, or, after a jump, strafe in and probe once more before deciding. Such a re-probe costs about 10 s but distinguishes "the wall is still there" from "the wall has ended".
4. **There is no countermeasure at all for longitudinal translation (distance along the wall).** The gyro cannot see translation; the side probe measures only the normal distance; the front probe at concave corners and S at convex corners each give a single absolute position along the wall. The odometry scale differs by about 20% between the open floor and the wall B site, and the map wall lengths are off by −22% to +53% as a result. This agrees with the assessment that toe slip is random and uncontrollable: rather than pursue more accurate compensation, it is better to accept it at the map level and correct wall lengths with geometric constraints from the corners and loop closure. This has not been tested experimentally.
5. **The sample is small.** There are 2 complete successes; the code changed between the 8 attempts, and the battery voltage varied between 7.1 and 7.7 V. Every "works" conclusion above needs many repetitions with frozen code before a success rate can be given.

---

## 4 Discussion

### 4.1 Open problems

1. **Distance along the wall is unobservable, and the odometry scale depends on the location.** 0.96 on open floor, 1.15–1.18 next to wall B. The effects of location and voltage have not been separated, and the scale of the long convex-corner walks has not been measured separately. Until the scale problem is solved, only the map's topology (order and type of corners) and directions can be trusted, not its lengths.
2. **The cause of the slip on the start wall A is unknown.** Walking straight only at the same spot needs about 21° of compensation; within the wall-following procedure about 32°; on open floor only 10–12°. It may be related to the floor there (material, slope), or to "walking right after a strafe"; the two have not been separated.
3. **Strafe distance is not controllable.** A 20 mm command actually moves 14–36 mm, varying from wall to wall, which causes gap oscillation and extra probes.
4. **The start-alignment reading is unverified.** Hand-placed starts read 3.6–22.4° on A/P, while careful parallel placement on a flat wall (the X6 zero-point calibration) read only +0.3 ± 1.5°. Whether the difference comes from the placement itself or from the wall or floor at the start, only a single ruler check has been made.
5. **The wall-end rule conflicts with large slip** (see §3, item 3).
6. **Slow.** Each probe takes about 4.5 s, probing takes more than half of the time, and a lap averages about 0.3 cm/s. Before the full mapping experiment the number of probes must come down, or each probe must get shorter.
7. **S is calibrated with only 4 points**, one of which is a +26 mm outlier.

### 4.2 Error sources

| Source | Affects | Magnitude |
|---|---|---|
| Odometry scale varies with location (and voltage): 0.96 vs 1.17 | Wall lengths, corner positions | Wall length −22 … +53%, corners 14–35 cm |
| Single A/P error (X6: σ 1.5° between placements, ~3° too large when facing the wall) | Online angle | Difference of two A/Ps, RMS 3.6°, max 7.3° |
| Random part of the lateral slip (walls B–D, σ 6.3° per interval) | Gap, straightness | ±11 mm per 100 mm; straightness 4–13 mm |
| Systematic part of the lateral slip (location-dependent, 8–32°) | Gap, false wall ends | 32–44 mm per 108 mm on the start wall |
| Actual strafe = 0.7–1.8 × the command | Gap oscillation | 5 ↔ 48 mm on wall B |
| Side-probe wall-distance noise (X5: σ 2.8 mm) | Estimate of the per-interval residual slip | ±4° for 54 mm intervals, ±2° for 108 mm |
| Translation from in-place turns (right turns: residual (0, −40) mm after compensation; left turns not compensated, inconsistent by ±5 cm) | Corner positions | About 4–5 cm per corner |
| S bias +9.5 mm (outlier +26 mm) | Forward distance at a convex corner | About 1–2 cm |
| F calibration residual (σ 5 mm) | Back-off distance at a concave corner | About 0.5 cm |

---

## Data and code

| Content | Result file (`code/logs/`) |
|---|---|
| Complete successes | `x8_20261128_163441.csv`, `x8_20261128_220025.csv` (one row per corner); `x8steps_` files of the same name (one row per step); `20261128_163441.csv`, `20261128_220025.csv` (50 Hz frame logs) |
| Failed attempts | `x8steps_20261128_161113` / `183719` / `205751` / `210416` / `211643` / `214703.csv`, each with a frame log of the same name |
| Single-corner runs (11-27) | `x8_20261127_171709.csv`, `x8_20261127_231754.csv` |
| Front probe F calibration | `probe_20261127_165018.csv`, `probe_20261127_165353.csv` |
| Sweep S calibration | `probe_20261128_155148.csv` |
| Open-floor odometry, strafes, turns | `x3odo_steps_20261128_172319.csv`, `x3odo_steps_x8_20261128_173245.csv`, `x3odo_steps_20261128_182844.csv` (backward), `x3odo_left_20261128_181154.csv`, `x3odo_right_20261128_181523.csv`, `x3odo_turn_20261128_180604.csv` / `182149.csv` |
| Odometry next to wall B | Frame logs `20261128_222746`, `223627`, `223941`, `224248.csv`. The ruler distances, 580 mm (9 walks) and 650 / 600 / 550 mm (drift 6 / 12 / 20°), are recorded only in this report |
| Straight walking only, next to the start wall | Frame log `20261128_215357.csv`. Lateral offset measured with a ruler: 70–75 mm over about 480 mm |

- Code:
  - `x8_follow.py` (`Follower`: main loop, `keep_gap`, `check_trend`, `concave`, `convex`, `find_end`);
  - `utils/robot.py` (lateral feed-forward in `walk`, TURN_SHIFT in `turn`, `strafe`, `wall_angle`, `sweep`, and constants such as ODO_SCALE, STRAFE_SCALE_L/R, SWEEP_BIAS);
  - `x3_odo.py` (odometry, strafe and turn calibration).
- The analysis and plotting scripts for this report are in `docs/experiments/scripts/x8/`:
  - `recon.py`: dead reckoning and contact points;
  - `fit.py`: fits wall lines, corner points and errors;
  - `data.py`: reads the step logs, computes residual slip and the time budget;
  - `figs.py`, `tables.py`: generate the figures and tables.
