"""A virtual clock driven by the physics, so a whole experiment can run faster than real time.

The MuJoCo thread calls tick(dt) after every 20 ms frame. Every module that does `import time`
(utils.robot, exp_follow, x8_follow, x9_loop, ...) gets this object as its `time` instead, so
time.time(), time.sleep() and time.perf_counter() all follow the simulated clock: a 10 s timeout
in robot.py is 10 s of simulated time, however fast the simulation runs.
"""
import sys
import threading
import time as _rt


class VClock:
    def __init__(self, max_speed=20.0):
        self.t = 0.0                      # simulated seconds since start
        self.epoch = _rt.time()           # time.time() = epoch + t
        self.max_speed = max_speed        # at most this many simulated seconds per real second
        self._cv = threading.Condition()
        self._real0 = _rt.perf_counter()

    # ---- the physics side ----
    def tick(self, dt):
        with self._cv:
            self.t += dt
            self._cv.notify_all()
        if self.max_speed:                # do not run away from the controller threads
            ahead = self.t / self.max_speed - (_rt.perf_counter() - self._real0)
            if ahead > 0:
                _rt.sleep(ahead)

    # ---- the time-module side ----
    def time(self):
        return self.epoch + self.t

    def perf_counter(self):
        return self.t

    monotonic = perf_counter

    def sleep(self, s):
        end = self.t + max(0.0, s)
        with self._cv:
            while self.t < end:
                self._cv.wait(0.5)

    def __getattr__(self, name):          # strftime, localtime, ... come from the real module
        return getattr(_rt, name)


def install(clock, root):
    """Give every already-imported module under the folder `root` the clock as its `time`."""
    n = 0
    for mod in list(sys.modules.values()):
        f = getattr(mod, '__file__', None) or ''
        if f.startswith(root) and (getattr(mod, 'time', None) is _rt or isinstance(getattr(mod, 'time', None), VClock)):
            mod.time = clock
            n += 1
    return n
