# X1–X5 Proprioceptive baseline: gyro heading, commanded odometry, wall hits while walking, standing side probe

2026-11-25 · Macaroon hexapod (ESP32, 18 PWM servos, no joint feedback) · raw data listed under "Data and code" at the end

## Purpose and core conclusions

**Purpose.** The research question is whether a hexapod can map the walls of an enclosed space and find the exit without vision, using proprioception only. X1–X5 answer a prerequisite question first: which quantities can the robot's three existing signals, the **total current**, the **IMU** and the **commanded odometry** (displacement integrated from the gait model), measure reliably, and how accurately? All of the wall-following and mapping algorithms in X6–X10 build on the measurement methods chosen here.

**Core conclusions.**

1. **Heading comes from integrating the gyro, and the bias must be re-estimated every time the robot stands still.** The standing bias is 0.698 °/s (σ = 0.089 °/s) and rose by 0.011 °/s within 5 min. Over the same 5 min, the heading error was 226° without bias removal, 3.5° with only the bias measured at power-up, and at most 0.65° with the bias averaged over the segment itself (the best that frequent re-estimation can achieve). Over 4 in-place turns the gyro error was +0.3% / +0.2% (≤ 1.2° per turn).
2. **The commanded heading from the gait model is unusable.** The actual turn is only 0.79 (clockwise) / 0.81 (counter-clockwise) of the command. Turns must be closed on the gyro.
3. **Straight-walk distance = 0.845 × commanded odometry** (hot-glue toes, hard indoor floor, n = 11). The ratio does not depend on distance: 0.837 / 0.863 / 0.843 at 30 / 50 / 100 cm, σ = 0.015. The error is therefore proportional and can be corrected by a single factor. The factor depends on the toe material and the floor, however: PLA toes on marble give only 0.79.
4. **Passive wall-hit detection while walking is unreliable.** The rule "peak current > 1.8 A and gz standard deviation > 6 °/s within the same half-cycle" detected only 6 of 11 wall hits, with 0 false alarms in 120 free-walking half-cycles. It is specific but not sensitive.
5. **The standing side probe (probe L) is reliable and accurate.** With a wall present it reported contact 29/30 times; the only miss occurred when the leg reached its 80 mm limit. There were 0 false alarms in 5 free-air trials. The leg extension is linear in the wall distance: ext = 0.891·gap + 20.5 mm, residual σ = 2.8 mm (max 5.7 mm). The current rise is ≤ 108 mA in free air and ≥ 160 mA on contact, so the threshold is set to 150 mA.

![Table 1](figures/x15_table1_summary.png)

*Table 1. Summary of X1–X5. "Target" is the specification set before the experiments.*

---

## 1 Platform and common methods

| Item | Setting |
|---|---|
| Robot | Macaroon hexapod. The coxa joints sit at the vertices of a regular hexagon of radius 98.4 mm (bearings 30°, 90°, …, 330°), legs pointing radially. Links coxa / femur / tibia = 62 / 76 / 132 mm. Standing joint angles (0°, 30°, 105°); standing toes are 260.4 mm from the body centre. |
| Gait | Tripod, period 2.5 s (half-cycle 1.25 s), up to 57 mm/s. |
| Toes / floor | PLA toes coated with hot glue; hard indoor floor. |
| Sensors | INA260: total current and bus voltage of all 18 servos. LSM6DSOX (body centre): 3-axis angular rate and acceleration. No joint position feedback and no foot force sensors. |
| Logging | ESP32 control loop at 50 Hz. Each frame logs the commanded velocity, commanded odometry (odo_x / odo_y / odo_yaw), the 18 commanded joint angles, current, voltage, IMU, operator marks (mark) and probe state. Data return to the PC over WiFi (UDP). The frame numbers in all 7 frame logs used in this report are continuous (Δt = 20 ms, no dropped frames). |
| Ground truth | Tape measure for distances; floor tape to align the start and end of the turns; spacer blocks to set wall distances (0 / 17 / 40 / 60 mm); a gamepad button marks the moment of a wall hit (written to the mark column). |

**Side-probe primitive** (defined in X5 and used throughout X6–X8). While probing, the other five legs stay in stance and only the probing leg moves:

1. The probing leg lifts 50 mm (50 mm/s).
2. It then extends in the probing direction at 20 mm/s (0.4 mm per frame).
3. The mean total current over the first 10 frames of the extension is the free-air baseline.
4. Two consecutive frames above "baseline + threshold" count as contact. If the leg reaches max (95 mm) without a trigger, the result is "no wall".
5. Retract and set the foot down.

Two further safeguards: the probe stops unconditionally at a current rise of 1.5 A, and probing is only allowed while the gait is stopped.

A probe result is expressed as the extension ext (mm). The wall distance gap is defined as the lateral distance from the standing toe to the wall surface. Probe L uses the left middle leg L2 and extends toward the left side of the body (+y).

---

## 2 X1 Standing gyro bias

**Method.** The robot stood still for 5.4 min (16 170 frames). gz was integrated with three bias treatments: no bias removal; subtracting the mean of the first 10 s only (simulating one calibration at power-up); and subtracting the mean of the whole segment (simulating frequent re-estimation).

![Figure 1](figures/x15_fig1_gyro.png)

*Figure 1. (a) Without bias removal the heading grows linearly at 0.70 °/s, reaching 226° after 5.4 min. (b) Heading error after bias removal. The orange line uses only the bias of the first 10 s; its error grows with the rising bias to 3.5°. The blue line uses the mean of the whole segment; its error stays below 0.65°. The grey band is the ±2° target. (c) X2: total heading after 4 in-place turns. The integrated gyro differs from the true 1440° by +0.3% / +0.2%; the commanded heading of the gait model overstates it by 27% / 24%.*

**Results.**

- Bias 0.698 °/s, white noise σ = 0.089 °/s.
- Per-minute averages show the bias rising monotonically from 0.692 to 0.703 °/s. A single bias measurement at power-up is therefore not enough; after 5 min the error exceeds the 2° target.
- The blue line represents the ideal case of re-estimating at every stop. White noise alone produces a random walk of only about 0.23° over 5 min (0.089 °/s × √(0.02 s × 323 s)); the rest comes from the slow bias drift.

**Adopted method** (implemented in the firmware). imu_yaw = ∫(gz − b) dt. Whenever the robot enters a standing state (RUN, gait stopped, not probing), b is updated with the mean gz of that standing period starting 0.5 s in. An update requires at least 1 s of samples with gz σ < 0.3 °/s, which excludes periods when someone moves the robot or the wall.

## 3 X2 In-place turns

**Method.** Four consecutive in-place turns, once clockwise (CW) and once counter-clockwise (CCW), with start and end aligned to floor tape; ground truth 1440°. The bias is the mean of the standing segment before the turns. The integrated gyro is compared with the commanded heading odo_yaw.

**Results** (Figure 1c).

- Gyro: CW 1444.8°, CCW 1442.4°, error +0.3% / +0.2% (+1.2° / +0.6° per turn), far better than the 5° per turn target.
- Commanded heading: CW 1833.8°, CCW 1779.9°; actual / commanded = 0.79 / 0.81.
- The commanded heading is systematically about 25% too high: the robot turns only about 80% of the command. A test on 11-14 with PLA toes found a 21% shortfall, consistent with this one, so the effect does not depend on the toe material or the floor. Possible causes are kinematic conflict between the stance legs (several legs on the ground pulling against each other) or backlash in the coxa servos; the two have not been separated.

## 4 X3 Straight-walk odometry

**Method.** Commanded straight walks of 30 / 50 / 100 cm, each repeated 3–4 times (11 trials in total). walk stops on the commanded odometry; the actual body displacement is measured with a tape measure.

![Figure 2](figures/x15_fig2_odometry.png)

*Figure 2. (a) Measured distance against commanded distance; the least-squares slope through the origin is 0.845. (b) Ratio per trial; horizontal lines are group means. Grey points are a reference from 11-14 with PLA toes and a 29.64 cm command.*

**Results.**

- Measured = 0.845 × commanded (n = 11); single-trial ratios range from 0.82 to 0.87, σ = 0.015.
- The ratio does not change with distance (0.837 / 0.863 / 0.843 at 30 / 50 / 100 cm), so the loss comes from each step falling a little short (slip during stance), not from a fixed loss at start or stop. After applying the factor the error is < 3%, within the ≤ 10% target.
- Repeatability within a distance is good, with a maximum spread of 1.5 cm.
- The factor depends on the contact conditions: 0.85 for hot glue on the hard floor, 0.86 for PLA on carpet and 0.79 for PLA on marble. A new toe or floor requires a new calibration. X8 recalibrates it with rubber toes; see the [X8 report](X8_L_wall_following.md).

## 5 X4 Wall-hit detection while walking

**Method.**

- The robot walked head-on into a wall at 40–57 mm/s: 2 sessions, 11 wall hits.
- Session 1 had 6 hits; the operator pressed a button at the start and end of each contact.
- Session 2 had 5 lighter hits; each time the robot pushed for only about one half-cycle and then backed off, and only the start of contact was marked.
- Normal forward, backward and sideways walking between the sessions serves as the free-walking control.
- The unit of analysis is the half-cycle, i.e. the stance phase of one tripod (1.25 s). Only half-cycles with a mean commanded speed > 40 mm/s are analysed.
- Two features per half-cycle: the peak total current and the standard deviation of gz.
- The rule fires when both exceed their thresholds: peak > 1.8 A and gz σ > 6 °/s.
- A wall hit counts as detected if any half-cycle overlapping its contact interval fires.

![Figure 3](figures/x15_fig3_collision_timeseries.png)

*Figure 3. Total current (maximum per 0.2 s). (a) Session 1: blue shading marks the contact intervals from the button. For the hit at 53.5–54.7 s the end button was pressed too early, so the shading is extended to the end of the next half-cycle (56.1 s). (b) Session 2: vertical lines mark the start of contact. Orange dots are half-cycles classified as wall hits.*

![Figure 4](figures/x15_fig4_collision_features.png)

*Figure 4. The two features of every half-cycle. Grey: free walking (n = 120); orange: half-cycles overlapping a contact interval (n = 22). The rule region is the upper right.*

**Results.**

- Session 1: 5/6 detected; session 2: 1/5; 6/11 in total. Free walking: 0/120 false alarms.
- The highest current spike occurs in the half-cycle in which the robot meets the wall (up to 2.44 A). While it keeps pushing afterwards, the current is no higher than in free walking, because the feet slip on the floor and no longer push on the wall.
- Free-walking half-cycles also reach peaks of 2.14 A (mostly while strafing or changing speed), so current alone cannot separate the classes; gz jitter is the main separating feature.
- The light hits of session 2 peak at only 1.70–1.95 A with gz σ of 4.6–6.3 °/s, entirely inside the free-walking distribution. The rule was tuned on session 1 and does not generalise across impact strengths.

**Practical conclusion.** Passive wall-hit detection is used only as a trigger in the "find a wall" phase, where a miss does no harm: the robot keeps pushing and the next half-cycle gives another chance. During wall following, walls ahead are found by the active front probe (probe F, see X8).

## 6 X5 Standing side probe

**Method** (leg L2, probe L, 50 mm lift; Figure 5a).

| Sub-experiment | True wall distance | Threshold / confirm frames / max extension | Trials |
|---|---|---|---|
| X5a free air | no wall | 0 (never stops, records the full free-air curve) / — / 80 mm | 5 |
| X5b | 0 / 17 / 40 / 60 mm | 300 mA / 3 frames / 80 mm | 5 each |
| X5b′ | 0 / 40 mm | 150 mA / 2 frames / 95 mm | 5 each |

![Figure 5](figures/x15_fig5_probe.png)

*Figure 5. (a) Geometry of probe L (top view, x forward): the L2 toe extends to the left from its standing position (260.4 mm from the centre); the extension at contact is ext. (b) ext at contact against the true wall distance. The blue line is the linear fit to the 300 mA data; the red cross is the only miss (the leg reached the 80 mm limit). The two data sets are offset horizontally by ±1.2 mm for visibility. (c) Current rise (peak − baseline). In free air the rise is only 79–108 mA even at full extension; on contact it is 313–430 mA (300 mA setting) and 160–247 mA (150 mA setting).*

**Results.**

- **Detection.** With a wall present, 29/30 trials reported contact. The only miss occurred at a 60 mm wall distance with the 80 mm extension limit: contact needed about 75 mm of extension, leaving only 5 mm of margin. 0 false alarms in 5 free-air trials.
- **Distance.** A fit to the 19 contacts at 300 mA gives ext = 0.891·gap + 20.5 mm, residual σ = 2.8 mm, max 5.7 mm. Inverted: gap = (ext − 20) / 0.89.
- **150 mA threshold.**
  - Stops earlier: 3.6 mm earlier at a 0 mm wall distance, 2.5 mm earlier at 40 mm.
  - Better repeatability: the ext range within one wall distance is ≤ 2.0 mm (≤ 5.6 mm at 300 mA).
  - Pushes on the wall with roughly half the force (rise 160–247 mA vs 313–430 mA).
  - With the formula above, the bias is −0.9 mm and −2.1 mm.
  - The largest free-air rise is 108 mA and the smallest contact rise is 160 mA, so a 150 mA threshold has margin on both sides.
- **Cost.** Each probe takes 3.3–7.6 s; the body heading changes by ≤ 0.9° and the commanded odometry does not change.

**Adopted method.** Threshold 150 mA, 2 confirm frames, maximum extension 95 mm. gap = (ext − 20) / 0.89.

---

## 7 Discussion

### 7.1 Open problems

1. **Wall-hit detection while walking is insensitive (6/11).** The strongest component of the current is the gait itself (stance switching, strafing); an impact only adds a spike of the same order in the first half-cycle. Two possible improvements are a baseline built from the history of current at the same gait phase (a residual method), and detecting "walking commanded but zero body acceleration". Neither has been tried.
2. **The odometry factor is not a constant.** X3 calibrated only one condition: hot-glue toes, hard floor, straight walking. During wall following the robot also walks diagonally, strafes and starts and stops often, and the factor changed after switching to rubber toes (see X8).
3. **The cause of the 20% turn shortfall is unknown.** Closing turns on the gyro sidesteps the problem, but the same mechanism may also cause the lateral slip seen in straight walking (X6 found a sideways drift of about 17°).
4. **The side probe is reliable only for gap ≲ 60 mm.** Beyond about 75 mm of extension the leg is nearly straight, the wall's reaction force points almost along the leg, and the servo load barely increases (in X6 the rise was only 130 mA at ext ≈ 95 mm).
5. **Small samples under a single condition.** X1 has 1 run, X2 one run per direction, X3 11 trials and X4 11 wall hits, all on one floor with one kind of toe.

### 7.2 Error sources

| Quantity | Main error sources | Magnitude |
|---|---|---|
| Gyro heading | Slow temperature drift of the bias; white-noise random walk; scale error | 0.011 °/s per 5 min; 0.23° / 5 min; ≤ 0.3% |
| Commanded odometry | Foot slip during stance; toe compliance; servo backlash (PWM servos have no feedback, commanded angle ≠ actual angle) | Systematic −15%, ±2% per trial |
| Side probe ext | Structural deflection (servos, leg, toe) between touching the wall and the current rising; baseline noise; detection delay (2 frames × 0.4 mm) | Fit intercept 20.5 mm (includes the toe half-width and the change in toe pose after lifting), residual σ 2.8 mm |
| Wall-hit detection | Current spikes inherent to the gait (1.8–2.1 A) overlap with impact spikes | Light hits are completely masked |

---

## Data and code

| Experiment | Frame log (`code/logs/`) | Result file |
|---|---|---|
| X1 | `20261125_145940.csv` | — |
| X2 CW / CCW | `20261125_150704.csv` / `20261125_150930.csv` | — |
| X3 | Hand-recorded tape measurements (data in Figure 2) | — |
| X4 session 1 / 2 | `20261125_154551.csv` / `20261125_161828.csv` | — |
| X5a / X5b / X5b′ | `20261125_155659.csv`, `20261125_161539.csv` | `probe_20261125_155101.csv` / `probe_20261125_155659.csv` / `probe_20261125_161538.csv` |

- Firmware: `firmware/hexapod/hexapod.ino`. Gyro bias re-estimation is in the "IMU heading" section; probing is the `Q` command.
- Probe test: `probe_test.py`.
- Analysis scripts: every figure and table is recomputed from the logs by the scripts in `docs/experiments/scripts/` and does not depend on the earlier reports.
