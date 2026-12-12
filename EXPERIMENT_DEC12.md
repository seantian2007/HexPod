# Dec 12 experiment: what to run

Branch `experiment`. Run everything from `code/` with the laptop on the robot's WiFi.
Each script makes its own folder `logs/<script>_<date>_<time>/` and saves the raw data there
(the 50 Hz frame log, every ESP32 line, every probe, every typed ruler reading, the settings in use).

**Before anything:** flash the firmware once (`firmware/hexapod/hexapod.ino`, OTA is fine). It adds
probe `R`, which moves the rear leg L3 straight backward. The rear-leg calibration needs it. Nothing
else in the firmware changed.

| # | Plan step | Command | What it does | Result it saves |
|---|---|---|---|---|
| 1 | Calibration: slope model | `python3 exp1_slope_cal.py --tilt` | Round trips over floor strips. Each leg stands still (IMU slope θ), walks 8 × 50 mm, then you type the ruler distance. Fits s = A + Bθ over all legs. | `trials.csv`, `fit.json`; answer **y** to write `calib/slope_model.json` |
| 2 | Calibration: corner calibration on its own | `python3 exp2_corner_cal.py corner --ruler --trials 3` | At a concave corner: the front leg does the back-and-forth calibration, the robot turns right, then the rear leg does it on the wall now behind. `--ruler` asks for the true toe-to-wall gap at every stop. | `cals.csv`, `stops.csv`; with `--ruler`, answer **y** to write the probe lines to `calib/probe_gain.json` |
| 3 | Baseline test (front end only) | `python3 exp3_baseline.py` | One lap with the X9 front end, unchanged. | `frontend_map.json`, `corners.csv`, `steps.csv` + raw data |
| 4 | Formal experiment | `python3 exp4_formal.py` | The same lap, plus the corner calibration at every right (concave) corner. Afterwards the offline back end solves the log and prints the map and every ablation. | as 3, plus `wall_scales.csv`, `backend.json`, `backend_maps.png` |

Run them in this order: 1 and 2 save calibration files that 3 and 4 then use.

## Corner calibration rule (Sean's)
- Right (concave) turn: **before** turning, the front leg calibrates the wall being finished. **After**
  turning, the rear leg calibrates the new wall against the wall just left.
- At the end of the new wall: another right turn means its front-leg result is merged with the rear-leg
  one (inverse-variance weights). A left turn means only the rear-leg result is used.
- A wall that starts and ends at left turns gets no calibration, only the slope prior.

## Ablations from the same log
```
python3 -m utils.backend logs/exp4_formal_<stamp>/                 # all of them
python3 -m utils.backend logs/exp4_formal_<stamp>/ --only full no_cal
```
`full`, `no_cal`, `no_slope`, `no_closure`, `slope_only`, `fixed_scale`, plus the front end's own map
(`frontend_raw`, `frontend_closure`). The table gives the wall-length rms %, turn rms, corner rms and NEES
against `x9_course.json` (`--truth other.json` for a new course, `--truth ""` for none).

## Useful options
- `exp3/exp4 --no-height` skips the wall-height probes (about 20 s per wall).
- `exp4 --cal-n 6` does more round trips per calibration (σ_s ≈ 7.7 % / √n).
- `exp2 front` / `exp2 rear` test one leg against a single wall.
- Ctrl-C stops any script cleanly. The data so far is still saved.
