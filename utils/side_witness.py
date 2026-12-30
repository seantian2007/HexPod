"""Acquire an existing side face at a stationary, initially front-cleared stance."""
import math

from utils.contact_geometry import CONTACT_SIGMA, TOE_L2
from utils.robot import PROBE_DX, SWEEP_X0

S_REACH_MAX = 70  # horizontal reach limit of the firmware's S probe
S_SWEEP_MIN = 10  # shortest allowed sweep, after a reach without contact


class IncompleteSideWitness(Exception):
    """A command lost its completion report or returned invalid geometry."""


def _point_or_miss(bot, side, reach):
    # S first extends sideways at x=+20. A later sweep contact is an edge,
    # and the scalar ext field is sweep travel, so only its actual FK point
    # during the reach phase can serve as a wall-normal measurement.
    sweep = side == 'S'
    limit = S_SWEEP_MIN if sweep else reach
    options = {'max_mm': limit}
    if sweep:
        options['reach'] = reach
    reading = bot.probe(side, **options)
    if not reading['contact']:
        ext = reading.get('ext')
        if (reading.get('by') != 'max_reach' or ext is None
                or not math.isfinite(ext) or abs(ext - limit) > 0.41):
            raise IncompleteSideWitness(f'{side} probe ended without a complete stroke')
        return None
    if reading.get('by') == 'hard_limit':
        raise IncompleteSideWitness(f'{side} reached the servo current limit')
    if sweep and reading.get('by') == 'current':
        return None
    point = reading.get('contact_point')
    if (reading.get('by') != ('reach' if sweep else 'current') or point is None
            or len(point) != 3 or not all(math.isfinite(v) for v in point)):
        raise IncompleteSideWitness(f'{side} contact lacks valid toe coordinates')
    x, y, _ = point
    expected_x = {'S': SWEEP_X0, 'L': 0., 'A': PROBE_DX, 'P': -PROBE_DX}[side]
    gap = y - TOE_L2[1]
    if abs(x - expected_x) > 0.5 or not 0 < gap <= reach + 0.5:
        raise IncompleteSideWitness(f'{side} contact lies outside the commanded stroke')
    return (x, gap)


def _wrap(degrees):
    return (degrees + 180) % 360 - 180


def observe_known_side(bot, wall_yaw, center_limit, *, heading_tolerance, yaw_tolerance):
    """Return the body-center gap to an already tracked line, or None.

    All three measurements are fresh. S/P/S brackets the center (x=0) and
    checks for net movement during the sequence. No gait command is issued.
    No individual contact is invented at the interpolated center.
    """
    initial_yaw = bot.yaw()
    relative = _wrap(wall_yaw - initial_yaw)
    if abs(relative) + heading_tolerance >= 45:
        return None
    slope = math.tan(math.radians(relative))
    s_reach = min(S_REACH_MAX, math.ceil(center_limit + SWEEP_X0 * slope))
    if s_reach < S_SWEEP_MIN:
        return None

    def observe(side, reach):
        point = _point_or_miss(bot, side, reach)
        if abs(_wrap(bot.yaw() - initial_yaw)) > yaw_tolerance:
            return None
        return point

    front = observe('S', s_reach)
    if front is None:
        return None
    # A rear toe on this straight face must be within the measured range
    # plus uncertainty from the existing heading and two contact readings.
    span = front[0] + PROBE_DX
    min_slope = math.tan(math.radians(relative - heading_tolerance))
    rear_reach = min(95, math.ceil(front[1] - span * min_slope + 2 * CONTACT_SIGMA))
    if rear_reach < S_SWEEP_MIN:
        return None
    rear = observe('P', rear_reach)
    if rear is None:
        return None
    angle = math.degrees(math.atan2(front[1] - rear[1], front[0] - rear[0]))
    if abs(_wrap(angle - relative)) > heading_tolerance:
        return None
    last = observe('S', min(s_reach, math.ceil(front[1] + CONTACT_SIGMA)))
    if last is None or abs(last[1] - front[1]) > CONTACT_SIGMA:
        return None
    front_gap = (front[1] + last[1]) / 2
    angle = math.degrees(math.atan2(front_gap - rear[1], span))
    if abs(_wrap(angle - relative)) > heading_tolerance:
        return None
    return dict(gap=rear[1] + (-rear[0] / span) * (front_gap - rear[1]),
                angle=angle, points=(front, rear, last))


def acquire_side_line(bot, center_limit, *, angle_limit, yaw_tolerance, line_tolerance, middle_missed=False):
    """Independently measure a starting line using at least three physical toe locations.

    The existing S probe has a transverse reach at x=+20 before its sweep.
    L at x=0 and a more distant A or P normally complete the three locations.
    If L misses, both A and P must touch. The final S bounds net recoil.
    """
    yaw = bot.yaw()
    # First collect independent evidence before agreeing on a heading. No
    # forward, lateral or turn command intervenes in this entire observation.
    max_slope = math.tan(math.radians(angle_limit))
    reach = min(S_REACH_MAX, math.ceil(center_limit + SWEEP_X0 * max_slope))
    first = _point_or_miss(bot, 'S', reach)
    if first is None or abs(_wrap(bot.yaw() - yaw)) > yaw_tolerance:
        return None
    points = []
    options = [('P', -PROBE_DX), ('A', PROBE_DX)]
    if not middle_missed:
        options.insert(0, ('L', 0.))
    for side, x in options:
        limit = min(95, math.ceil(first[1] + abs(x - first[0]) * max_slope + CONTACT_SIGMA))
        sample = _point_or_miss(bot, side, max(S_SWEEP_MIN, limit))
        if abs(_wrap(bot.yaw() - yaw)) > yaw_tolerance:
            return None
        if sample is not None:
            points.append(sample)
        if len(points) == 2:
            break
    if len(points) != 2:
        return None
    last = _point_or_miss(bot, 'S', min(reach, math.ceil(first[1] + CONTACT_SIGMA)))
    if (last is None or abs(last[1] - first[1]) > CONTACT_SIGMA
            or abs(_wrap(bot.yaw() - yaw)) > yaw_tolerance):
        return None

    points.append((first[0], (first[1] + last[1]) / 2))
    left, middle, right = sorted(points)
    dx = right[0] - left[0]
    slope = (right[1] - left[1]) / dx
    angle = math.degrees(math.atan(slope))
    gap = left[1] - slope * left[0]
    if abs(angle) > angle_limit or abs(middle[1] - (gap + middle[0] * slope)) > line_tolerance:
        return None
    return dict(gap=gap, angle=angle, points=(first,*points[:2],last))
