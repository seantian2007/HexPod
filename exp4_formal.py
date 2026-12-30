"""Run the formal ripple mapping lap with side-gap EKF and factor-graph smoothing.

The standard run uses the firmware's commanded toe point for each contact and
the MuJoCo motion table for translation. Corner and edge scale calibration are
off. Previous probe models are available with --legacy-probes or an explicit
legacy calibration mode. On hardware the default front check probes L1, then
R1 (firmware command H), before each forward step. Use --no-right-probe for a
left-only comparison. The formal Ripple EKF uses short side probes by default;
--no-short-probes selects the original full-stroke tracking comparison.
During a missed side contact, the follower can sample additional toe locations at
the same stop to reestablish the wall using this run's measurements. The raw
strokes are logged; inferred center gaps are used only for control.
Wall heights are a separate diagnostic (--height).

Start beside a wall with the wall on the robot's left:
    python3 exp4_formal.py
    python3 exp4_formal.py --truth measured_course.json  # optional display and scoring

The frames CSV and probe events in logs/exp4_formal_<stamp>/ preserve the current
trace and commanded contact coordinates. Replay the factor graph with:
    python3 -m utils.backend logs/exp4_formal_<stamp>/
"""
from exp_follow import run_lap

if __name__ == '__main__':
    run_lap('exp4_formal', __doc__.splitlines()[0], cal=True)
