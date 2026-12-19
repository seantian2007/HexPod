"""Start a simulated robot link on a virtual clock: MuJoCo ('mj') or the old kinematic model ('kin').

    from sim.harness import make_link
    link, clock = make_link('mj', walls=..., seed=3)
    bot = Robot(link, record=False, gait='ripple')

make_link() must be called AFTER the experiment modules are imported (it swaps their `time` for
the virtual clock) and before any Robot is made.
"""
import os
import sys
import threading

from . import kin_link
from .vclock import VClock, install

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # code/


class _KinTime:
    """kin_link's own `time`: the integrator thread's sleep(dt) ticks the clock, other threads wait on it."""

    def __init__(self, clock):
        self.c, self.loop = clock, None

    def sleep(self, s):
        if threading.current_thread() is self.loop:
            self.c.tick(s * kin_link.WARP)
        else:
            self.c.sleep(s)

    def __getattr__(self, n):
        return getattr(self.c, n)


def make_link(kind='mj', walls=None, heights=None, seed=1, gait='ripple', max_speed=20.0, **kw):
    clock = VClock(max_speed=max_speed)
    install(clock, ROOT)
    if kind == 'mj':
        from .mj_link import MjLink
        link = MjLink(clock, walls, heights=heights, seed=seed, gait=gait, **kw)
    else:
        kt = _KinTime(clock)
        kin_link.time = kt
        kin_link.V_MAX = {'tripod': 0.38, 'ripple': 0.16, 'wave': 0.075}[gait] * 150
        world = kin_link.World(seed=seed, walls=walls, heights=heights, **kw)
        orig = threading.Thread.start
        link = kin_link.SimLink.__new__(kin_link.SimLink)
        # start its integrator thread and remember which one it is
        def start(th, _o=orig):
            if kt.loop is None:
                kt.loop = th
            _o(th)
        threading.Thread.start = start
        try:
            kin_link.SimLink.__init__(link, world)
        finally:
            threading.Thread.start = orig
    return link, clock
