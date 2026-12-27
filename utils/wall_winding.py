"""Estimate the total signed turn between walls from existing stationary side probes."""
import math
from collections import deque
from typing import NamedTuple


class ProbeReading(NamedTuple):
    wall: int
    side: str
    gap: float
    minute: float
    yaw: float
    command_x: float
    command_y: float
    command_yaw: float


class WallDirection(NamedTuple):
    minute: float
    yaw: float
    along_wall: bool


class WallWinding:
    def __init__(self, probe_dx):
        self.probe_dx = probe_dx
        self.stroke = deque(maxlen=3)
        self.readings = {}
        self.committed = {}

    def observe(self, wall, side, hit, frame, inline):
        """Keep an A/P/L line only when all three strokes saw a single stationary face."""
        gap = hit.get('gap')
        keys = ('frame', 'imu_yaw', 'odo_x', 'odo_y', 'odo_yaw')
        if (side not in ('A', 'P', 'L') or not hit.get('contact') or gap is None
                or not math.isfinite(gap) or not frame
                or any(frame.get(k) is None or not math.isfinite(frame[k]) for k in keys)):
            self.stroke.clear()
            return
        self.stroke.append(ProbeReading(wall, side, gap, frame['frame'] / 3000.0,
                                        frame['imu_yaw'], frame['odo_x'], frame['odo_y'], frame['odo_yaw']))
        if [r.side for r in self.stroke] != ['A', 'P', 'L']:
            return
        a, p, l = self.stroke
        if a.wall != wall or p.wall != wall or not 0 < l.minute - a.minute <= 0.55:
            return
        for r in (p, l):
            if (math.hypot(r.command_x - a.command_x, r.command_y - a.command_y) > 0.5
                    or abs(r.command_yaw - a.command_yaw) > 0.3):
                return
        if (min(a.gap, p.gap, l.gap) <= 4 or abs(a.gap - p.gap) > 22
                or abs(l.gap - (a.gap + p.gap) / 2) > 3):
            return
        # The firmware yaw is continuous. The signed A/P slope rotates the
        # heading into the wall tangent; left is the positive body y-axis.
        yaw = (a.yaw + p.yaw) / 2 + math.degrees(math.atan2(a.gap - p.gap, 2 * self.probe_dx))
        reading = WallDirection((a.minute + p.minute) / 2, yaw, inline)
        self.readings.setdefault(wall, []).append(reading)

    def commit(self, wall, minute):
        self.committed[wall] = minute

    def discard(self, wall):
        self.readings.pop(wall, None)
        self.committed.pop(wall, None)
        self.stroke.clear()

    def winding(self, last_wall, gyro_rate):
        """Sum only turns between faces. Return None if any boundary lacks an observation."""
        if gyro_rate is None or not math.isfinite(gyro_rate):
            return None
        total = 0.0
        previous = None
        for wall in range(1, last_wall + 1):
            if wall not in self.committed:
                return None
            entry, following = [], []
            for r in self.readings.get(wall, []):
                if r.along_wall:
                    following.append(r)
                elif abs(r.minute - self.committed[wall]) <= 1.1:
                    entry.append(r)
            if not entry and not following:
                return None
            first = entry[-1] if entry else following[0]
            if previous is not None:
                interval = first.minute - previous.minute
                if interval <= 0:
                    return None
                delta = first.yaw - previous.yaw - gyro_rate * interval
                total += (delta + 180) % 360 - 180
            previous = following[-1] if following else first
        return total
