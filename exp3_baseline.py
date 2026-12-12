"""Dec 12 experiment, part 3: BASELINE = front end only.

One lap around the course with the X9 front end exactly as it ran on 2026-11-29 (gap + slip EKF,
floor-slope walk scale from calib/slope_model.json, loop closure), no corner calibration.
The front end's own map (dead reckoning + probes + x9 loop-closure correction) is the baseline.

Run from code/, robot next to the start wall (wall on its LEFT, L2 toe ~25 mm away), WiFi joined:
    python3 exp3_baseline.py                  # one lap, wall heights on
    python3 exp3_baseline.py --no-height      # skip the wall-height probes (~20 s per wall)
    python3 exp3_baseline.py --truth ""       # no tape comparison in the printout

Raw data -> logs/exp3_baseline_<date>_<time>/ (frames csv, events.jsonl, config.json,
frontend_map.json, corners.csv, steps.csv). The back end can be run on it too
(python3 -m utils.backend <folder>), e.g. to see what loop closure + slope prior alone give.
"""
from exp_follow import run_lap

if __name__ == '__main__':
    run_lap('exp3_baseline', __doc__.splitlines()[0], cal=False)
