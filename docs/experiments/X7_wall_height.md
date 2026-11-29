# X7 Wall height classes: standing side probes at rising heights

2026-11-25 (two-point calibration, no body shift); 2026-11-27 (three-point calibration, body shifted 30 mm to the right for high probes) · raw data listed at the end

## Purpose and core conclusions

**Purpose.** Mapping needs to tell two kinds of obstacle apart: walls that block the way, and low obstacles that the robot can step over or clear by lifting a leg. X7 measures wall height with the side-probe primitive (probe L). A continuous reading is not needed; the question is only "in which height band does the top of the wall lie?"

**Core conclusions.**

1. **Height classification is reliable.** The robot side-probes at real toe heights of 15 / 30 / 45 / 60 / 80 / 100 / 120 mm from low to high, stops at the first probe that misses the wall, and reports the band [lo, hi) containing the wall top. In 12 validation rounds all answers were correct, with 0 misclassifications: no wall 1 round; 20, 55 and 80 mm walls 3 rounds each; a 100 mm box 2 rounds. In 1 further round the wall was too far away to reach at the higher levels, and the program correctly returned "no answer" instead of a false result.
2. **A lifted leg sags, and the sag is larger at lower heights.** Commanded minus real height is 22.5 mm at 20 mm, 7.5 mm at 55 mm and 5 mm at 100 mm. A fixed offset does not work; the command is looked up from a three-point piecewise-linear calibration lift_for(h).
3. **For high probes the body first shifts 30 mm to the right.** Above a commanded lift of 60 mm the femur reaches its 75° limit and the toe can no longer rise vertically. The body is then translated 30 mm with the body IK (all six feet stay in place), and moved back after the probe, so no joint limit has to be relaxed. Calibrated with measurements up to 100 mm; the levels go up to 120 mm (calibration extrapolated); the firmware allows commands up to 150 mm (about 148 mm by extrapolation, not verified).
4. **The range of answerable wall distances narrows with height.** For h ≤ 50 mm, wall distances 0–73 mm can be answered; for h of 60–100 mm about 0–45 mm; at h = 120 mm only 10–43 mm. The program uses the ext of the previous contact to decide whether the next level can still reach the wall, and skips it if not, so that "cannot reach the wall" is not mistaken for "cleared the wall top".
5. **Cost.** Probing all seven levels takes about 51 s. A low probe takes 4.6–6.3 s; a high probe with the body shift 8.2–10.2 s.

![Table 1](figures/x7_table1_summary.png)

*Table 1. Summary of X7.*

---

## 1 Method

### 1.1 A single side probe

The X5 side-probe primitive is reused ([X1–X5 §1](X1-X5_baseline.md#1-platform-and-common-methods)):

1. Leg L2 lifts to the commanded height lift, then extends to the left at 20 mm/s.
2. The mean total current over the first 10 frames of the extension is the baseline; two consecutive frames above "baseline + 150 mA" count as contact.
3. If the leg reaches the largest extension allowed at the current height without a trigger, the result is "no wall at this height".

Higher lifts need two additional measures:

- **Lifts above about 55 mm.** The femur reaches its 75° limit and the toe can no longer rise vertically; it must extend while it rises. The firmware holds a minimum-extension table ext_min(z), computed from the IK with a 5 mm margin.
- **Commanded lift > 60 mm.** The body is first translated 30 mm to the right with the body IK (30 mm/s, 1 s, all six feet stay in place); then the leg lifts, extends, retracts and sets down, and finally the body moves back. After the shift the L2 coxa is 30 mm farther from its toe, which is like standing farther from the wall, so the toe can rise higher. ext and gap are still computed in the original stance and keep their meaning. The whole path of the five stance legs and of the probing leg was checked with the IK. Low probes do not shift the body, because after the shift the leg is straighter and contact changes the current less (see X6).

### 1.2 Levels and calibration

- **Levels** (`robot.wall_height`).
  - Probe at real heights h ∈ {15, 30, 45, 60, 80, 100, 120} mm from low to high, with commanded height lift_for(h).
  - Each contact sets lo = h; the first miss sets hi = h and stops. The wall top lies in [lo, hi).
  - lo = 0 means even the lowest level missed (no wall, or a wall below 15 mm); an empty hi means the wall is taller than the highest level.
- **Sag calibration** (`--raw` mode).
  - Against walls of known height (20 mm, 55 mm, 100 mm), sweep the commanded lift in steps of 5–10 mm.
  - The midpoint between "last contact" and "first clear" is the command for that wall height.
  - Interpolate piecewise-linearly between the three points; extrapolate at both ends with the slope of the end segment.
  - The resolution is half the sweep step: ±2.5 mm (20, 55 mm) and ±5 mm (100 mm).
- **Skip what cannot be reached** (`can_reach`).
  - A miss at a high level can mean that the toe cleared the wall top, or only that it could not reach the wall. From the current alone the two cases are indistinguishable (Figure 4).
  - Before each next level, the ext of the previous contact plus 5 mm (on the same wall, ext grows by 3.7 mm per level on average, see §2.3) is compared with the extension window of that height, [ext_min + 8, ext_max − 1].
  - If it falls outside the window, the level is not probed and the output is limit = h, i.e. "no answer at this level and above".

**Sample.** The validation rounds are:

- 11-25, two-point calibration (no body shift): no wall 1 round; 20, 55 and 80 mm walls 3 rounds each. The highest level at the time was 60 mm.
- 11-27, three-point calibration with the body shift: 100 mm box, 3 rounds.

In all rounds the L2 toe was about 25 mm from the wall, except one round at about 43 mm. The sweep data of the sag calibration are recorded separately and not counted in the validation.

---

## 2 Results

### 2.1 Leg sag

![Figure 1](figures/x7_fig1_sag.png)

*Figure 1. (a) Raw sweeps of the sag calibration. Each point is one side probe: filled = touched the wall, open = cleared the wall. Orange diamonds are the calibration points (midpoint between touch and clear); the orange line is lift_for(h); the grey line is "no sag". The 100 mm data were taken with the body shifted to the right. (b) Sag at each height; error bars are half the sweep resolution.*

- The sag decreases monotonically with height: 22.5 → 7.5 → 5 mm. A fixed 22.5 mm offset classifies the 20 mm wall correctly but puts the 55 mm wall one level too low. Linear extrapolation from the first two points would predict a command of about 88 for 100 mm; the measurement needs 100–110.
- Two possible causes (neither confirmed by experiment):
  - after the leg lifts and extends, the gravity lever arms on the femur and tibia change, and so does the direction in which the servo backlash flips;
  - the 100 mm point was measured with the body shifted to the right, so the leg pose is different to begin with.

### 2.2 Classification validation

![Figure 2](figures/x7_fig2_validation.png)

*Figure 2. Each bar is the output band [lo, hi) of one round; black lines are the true heights. The 80 mm group was measured on 11-25, when the highest level was 60 mm, so the output is "≥ 60" (arrow). The orange bar is the refused round: after touching at the 80 mm level, the 100 mm level could no longer reach the wall, so it was not probed.*

- In 12/12 rounds the output band contains the true height, with 0 misclassifications.
- The refused round happened with the wall farther away (about 43 mm). At lift 80 ext was already 68 mm, while the largest extension at lift 100 is only 71 mm, so can_reach decided not to probe. Before can_reach was introduced, the same situation (x7_20261125_191318, round 3) was falsely reported as "wall top in [80, 90)".

### 2.3 Answerable range and ext creep

![Figure 3](figures/x7_fig3_reach_creep.png)

*Figure 3. (a) Range of wall distances that can be answered at each toe height, converted from the firmware extension window ext_min / ext_max plus the program margins. The body shift starts at h ≈ 51 mm and the range drops from 73 mm to about 45 mm. The grey region is extrapolated. (b) Change of the contact ext relative to the 15 mm level as the same wall is probed at rising levels (one line per round).*

- The body shift buys height at the cost of range: for h > 51 mm the upper limit of the wall distance falls from 73 mm to about 45 mm; for h > 100 mm the lower limit also rises (if the wall is too close, the toe touches it before reaching its height).
- **ext creeps with height.** On the same wall the contact ext grows by 3.7 mm per level on average (2.1–5.5 mm per level). In the 100 mm box rounds, the ext at the 30 mm level was 1–4 mm smaller than at 15 mm, so the creep is not monotonic either.

### 2.4 Signal of a high probe

![Figure 4](figures/x7_fig4_high_probe.png)

*Figure 4. The last two high probes of x7_20261127_151045 round 3 (h = 100 mm touched; h = 120 mm did not). Top: total current (maximum per 0.1 s); the red line is the detection threshold. Bottom: ext. Blue shading marks the extension phase.*

- The baseline during extension is about 0.69 A, and contact raises the current by only about 150 mA, just above the threshold. The large current peaks (1.0–1.25 A) occur during the body shift and the retraction, so contact detection must be restricted to the extension phase and use that phase's own baseline. The firmware does exactly this.
- At h = 120 mm the toe extends all the way to the 68 mm limit and the current stays below the threshold. In this plot that looks exactly like "the wall is beyond 70 mm and out of reach", which is why can_reach is needed.

---

## 3 Discussion

### 3.1 Open problems

1. **Few samples, nothing tested near the band edges.** Each wall height was tested in only 2–3 rounds, all at a wall distance of about 25 mm. None of the wall heights lies on a level boundary. When the real height is close to a boundary (e.g. 58 mm), the ±2.5–5 mm calibration resolution may put it in the wrong band.
2. **Above 100 mm everything is extrapolated.** Neither the 120 mm level nor the 150 mm command has been calibrated against a real wall. Whether the sag keeps decreasing at greater heights is unknown.
3. **The cause of the sag is not understood.** A different toe, a different battery (voltage affects the servo holding force) or a different stance may each require recalibrating lift_for. A `--raw` sweep takes about 3 min.
4. **The cause of the ext creep is unknown.** The leg may be less stiff the higher it is and be bent more by the wall; the contact point on the toe may move; or each probe may push the body away by 1–2 mm (observed in the X6 zero-point calibration). can_reach currently handles it only with the empirical +5 mm. If the ext at height is ever used to compute wall distances, the creep has to be understood first.
5. **Slow.** Probing all seven levels takes about 51 s. Most mapping situations need only one answer, e.g. "is it lower than 60 mm, can the robot step over it?", so only the one or two relevant levels should be probed.

### 3.2 Error sources

| Source | Effect | Magnitude |
|---|---|---|
| A lifted leg sags under gravity (servo backlash flips, leg compliance) | Real toe height below the command | 5–22.5 mm, depending on height |
| Step size of the calibration sweep | Uncertainty of the level boundaries | ±2.5 mm (≤ 55 mm), ±5 mm (100 mm) |
| Smaller extension range for high probes | A slightly distant wall cannot be reached, only a refusal is possible | For h ≥ 60 mm the wall distance must be ≲ 45 mm |
| Repeatability of the body shift | Small stance differences before and after the shift | Not quantified |
| Weak contact signal (rise about 150 mA, right at the threshold) | A missed contact would be read as "cleared the wall top" | No misses observed; free-air rise ≤ 108 mA (X5) |

---

## Data and code

| Content | Result file (`code/logs/`) |
|---|---|
| Sag calibration `--raw`: 20 mm / 55 mm / 100 mm box | `x7_20261125_184201.csv` / `x7_20261125_184909.csv` / `x7_20261125_191318.csv` (rounds 1–2; round 3 is the out-of-reach counterexample) |
| Validation: no wall / 20 / 55 / 80 mm | `x7_20261125_183624.csv` / `185414` / `185228` / `185600` |
| Validation: 100 mm box (body shifted right) | `x7_20261127_151045.csv` (frame log `20261127_151045.csv`, i.e. Figure 4) |
| Debugging rounds before the calibration was finished (not counted) | `x7_20261125_183744.csv`, `184521`, `184644`, `192149` |

- Code: `HEIGHTS`, `HEIGHT_CAL`, `lift_for()`, `probe_reach()`, `can_reach()` and `wall_height()` in `utils/robot.py`; the high-probe branch of side L in the firmware `Q` command (`PROBE_SHIFT` = 30 mm, extension tables `PROBE_SEMIN/SEMAX`); experiment script `x7_height.py` (`--raw` for the raw command sweep, `--all` to probe every level).
