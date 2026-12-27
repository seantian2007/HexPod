"""Inject two repeatable leftward G hits and one forward miss on E, in simulation only."""
def install(strategy):
    if strategy not in ('early', 'late'):
        raise ValueError(strategy)
    import x8_follow
    from utils.robot import Robot
    base_g = x8_follow.Follower.front_g
    base_probe = Robot.probe
    state = 0

    def report(f, ext, reach, follower):
        bx = 225.4806 + reach
        by = 130.191 + ext - reach
        p = [bx, by, -59.5]
        follower.log(ev='test_false_G', ext=ext, reach=reach, original=int(f['contact']))
        return dict(f, contact=True, left=True, ext=ext, bx=bx, by=by,
                    contact_point=p, side='G', probe_frame=follower.bot.link.frame.get('frame'))

    def trial_g(self, fwd=x8_follow.G_FWD):
        nonlocal state
        f = base_g(self, fwd)
        on_E = abs((self.bot.link.yaw + 153.0 + 180.0) % 360.0 - 180.0) <= 28.0
        if len(self.corners) != 3 or self._mark is not None or not on_E:
            return f
        if state == 0 and fwd == x8_follow.G_FWD:
            if (strategy == 'early' and self.dist >= 40) or (strategy == 'late' and f['contact'] and not f.get('left')):
                state = 1
                return report(f, 126.4, fwd, self)
        if state == 1 and fwd == x8_follow.G_FWD2:
            state = 2
            return report(f, 110.0, fwd, self)
        return f

    def trial_probe(self, side, *args, **kwargs):
        nonlocal state
        f = base_probe(self, side, *args, **kwargs)
        if state == 2 and side == 'F':
            state = 3
            self._event('test_false_F', original=int(f['contact']))
            return dict(f, contact=False)
        return f

    x8_follow.Follower.front_g = trial_g
    Robot.probe = trial_probe
