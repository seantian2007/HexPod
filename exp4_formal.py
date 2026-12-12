"""Dec 12 experiment, part 4: FORMAL = front end + corner calibration + offline back end.

Same lap as exp3_baseline.py, plus the corner scale calibration at every concave (right) corner
(utils/corner_cal.py):
  * before the right turn: front leg (L1, probe F) on the wall ahead, --cal-n round trips
    -> s of the wall being finished;
  * after the turn and the settle: rear leg (L3, probe R, needs the Dec 12 firmware) on the wall
    just left -> s of the new wall;
  * a wall's s = both merged when it ends in another right turn, the rear one only when it ends
    in a left (convex) turn. A wall that starts AND ends convex gets none (slope prior only).
At the end the back end (utils/backend.py, factor graph) runs on this run's log and prints the
full map and the ablations (no corner cal / no slope prior / no loop closure / fixed scale).
Any ablation can be re-run later from the same log: python3 -m utils.backend <folder>

Run from code/, robot next to the start wall (wall on its LEFT, L2 toe ~25 mm away), WiFi joined:
    python3 exp4_formal.py                    # one lap, 4 round trips per calibration
    python3 exp4_formal.py --cal-n 6 --no-height

Raw data -> logs/exp4_formal_<date>_<time>/ (as exp3, plus wall_scales.csv and the cal_stop /
cal_result events; back end results -> backend.json, backend_<ablation>.png).
"""
from exp_follow import run_lap

if __name__ == '__main__':
    run_lap('exp4_formal', __doc__.splitlines()[0], cal=True)
