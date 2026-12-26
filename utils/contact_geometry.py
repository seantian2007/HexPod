"""Body-frame contact points reported by the firmware during a probe."""

import math

from constants import F_DEFAULT

TOE_L1 = tuple(float(v) for v in F_DEFAULT[3])
TOE_L2 = (0.0, float(F_DEFAULT[4][1]), float(F_DEFAULT[4][2]))
# Initial measurement uncertainty in mm for a current-triggered commanded toe.
# A design setting to validate against the new hardware runs.
CONTACT_SIGMA = 8.0


def reported_point(result):
    """Read a finite commanded toe position, including its height."""
    try:
        point = tuple(float(result[axis]) for axis in 'xyz')
    except (KeyError, ValueError, TypeError):
        return None
    return point if all(math.isfinite(value) for value in point) else None
