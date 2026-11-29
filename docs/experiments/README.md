# Stage 8 experiment reports: proprioceptive mapping with a vision-free hexapod

The platform is the Macaroon hexapod (ESP32, 18 PWM servos without position feedback). The only sensing available is the total current (INA260), an IMU (LSM6DSOX) and commanded odometry; there is no camera and no range sensor. Each report opens with its purpose and core conclusions, followed by methods, results and discussion (open problems and error sources), and ends with the raw data files and the code it is based on.

| Report | Content | Key numbers |
|---|---|---|
| [X1–X5](X1-X5_baseline.md) | Baseline measurements: gyro bias and in-place turns, straight-walk odometry, wall-hit detection while walking, standing side probe L | Gyro error over 4 turns ≤ 0.3%; odometry scale 0.845 (hot-glue toes); wall-hit detection 6/11 with 0/120 false alarms; side probe 29/30, wall-distance residual σ 2.8 mm |
| [X6](X6_wall_angle.md) | Standing two-point side probe A/P: measure the angle to the wall and align to it | Residual after alignment RMS 1.4°; zero point ±1.5° (between placements); overestimates by ~3° when the nose points toward the wall; uncompensated straight walking drifts sideways by 17–19° |
| [X7](X7_wall_height.md) | Side probes at rising heights to find the height band of a wall | 12/12 correct; above 60 mm the body first shifts 30 mm to the right; all seven levels take ~51 s |
| [X8](X8_L_wall_following.md) | Following an L-shaped wall (2 concave + 2 convex corners) and reconstructing the map; evaluation of the countermeasures against slip | 12/12 corners classified correctly, angle RMS 3.6°; full course 2/8; wall-length error −22 … +7% (the odometry scale depends on the location) |

## File layout

- `figures/`: every figure and statistics table in the reports (PNG).
- `scripts/`: the analysis scripts that regenerate these PNGs from the raw logs in `code/logs/` (`logs/` is not in git).
  - Requirements: Python 3, numpy, pandas, matplotlib.
  - Run in `scripts/`: `python3 x15.py`, `python3 x15_table.py`, `python3 x6.py`, `python3 x6_table.py`, `python3 x7.py`, `python3 x7_table.py`.
  - X8 (run in `scripts/x8/`):
    1. run `python3 recon.py <run> <scale>` once for each of the two full runs (`20261128_163441`, `20261128_220025`) and each of the two scales (`0.955`, `1.17`);
    2. then run `python3 fit.py`;
    3. finally run `python3 figs.py` and `python3 tables.py`.
