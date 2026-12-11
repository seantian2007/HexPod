import marimo

__generated_with = "0.25.2"
app = marimo.App(width="medium", app_title="HexPod Academy · Stage 7 Real-time")


@app.cell(hide_code=True)
def _():
    import marimo as mo
    import numpy as np
    import json
    import sys
    IN_BROWSER = sys.platform == "emscripten"
    return IN_BROWSER, json, mo, np


@app.cell(hide_code=True)
def _(mo):
    _q = mo.query_params().get("lang")
    lang = mo.ui.dropdown(options={"English": "en", "中文": "zh"},
                          value="中文" if _q == "zh" else "English", label="🌐")
    return (lang,)


@app.cell(hide_code=True)
def _(TEXT, lang):
    def t(key):
        return TEXT.get(lang.value, TEXT["en"]).get(key, TEXT["en"].get(key, key))
    return (t,)


@app.cell(hide_code=True)
def _(lang, mo, progress, t):
    mo.vstack([
        mo.hstack([mo.md(f"**HexPod Academy** · {t('crumb')}"), lang], justify="space-between", align="center"),
        mo.md(t("intro")),
        progress,
    ])
    return


@app.cell(hide_code=True)
def _(mo, ok1, ok2, ok3, ok4, t):
    _steps = [ok1, ok2, ok3, ok4]
    _names = ["clock", "scheduler", "clamp", "states"]
    _chips = " ".join(
        f"<span style='display:inline-block;padding:2px 10px;margin:2px;border-radius:99px;"
        f"background:{'#2b8a5733' if s else '#8882'};font-family:monospace;font-size:13px'>"
        f"{'✓' if s else '○'} {i + 1} · {n}</span>" for i, (s, n) in enumerate(zip(_steps, _names)))
    _done = sum(bool(s) for s in _steps)
    _reward = ("🏆 " + t("all_unlocked")) if _done == len(_steps) else ("🔒 " + t("locked_n").format(n=len(_steps) - _done))
    progress = mo.md(f"{_chips}<br><span style='font-size:14px'>{_reward}</span>")
    return (progress,)


@app.cell(hide_code=True)
def _(mo, t):
    mo.md(t("given_md"))
    return


@app.cell
def _(np):
    # ── Given (Stages 1-5 and the Stage 6 page) — you don't need to change anything here ──
    L1, L2, L3 = 62.0, 76.0, 132.0
    LIMITS = [(-45, 45), (-75, 75), (15, 165)]
    LEGS = ["R1", "R2", "R3", "L1", "L2", "L3"]
    MOUNTS = [(85.2, -49.2, -30), (0, -98.4, -90), (-85.2, -49.2, -150),
              (85.2, 49.2, 30), (0, 98.4, 90), (-85.2, 49.2, 150)]
    HOME_FEET = np.array([[mx + 162 * np.cos(np.radians(a)), my + 162 * np.sin(np.radians(a)), -89.5]
                          for mx, my, a in MOUNTS])                 # p0: home foot positions, body frame (mm)
    GAITS = {"tripod": (1 / 2, [0, 1 / 2, 0, 1 / 2, 0, 1 / 2]),     # (beta, delta for R1 R2 R3 L1 L2 L3)
             "ripple": (2 / 3, [1 / 6, 5 / 6, 1 / 2, 2 / 3, 1 / 3, 0]),
             "wave": (5 / 6, [1 / 3, 1 / 6, 0, 5 / 6, 2 / 3, 1 / 2])}
    PERIOD = {"tripod": 2.5, "ripple": 3.0, "wave": 6.0}             # T, seconds per cycle
    H_LIFT = 30.0                                                    # swing height, mm

    def ik(x, y, z):
        """Foot in the leg frame -> (θ1, θ2, θ3) in degrees, knee up; None if out of reach or past a limit."""
        t1 = np.degrees(np.arctan2(y, x))
        u = np.hypot(x, y) - L1
        c = (u * u + z * z - L2 * L2 - L3 * L3) / (2 * L2 * L3)
        if abs(c) > 1:
            return None
        t3 = np.arccos(c)
        t2 = np.degrees(np.arctan2(z, u) + np.arctan2(L3 * np.sin(t3), L2 + L3 * np.cos(t3)))
        a = np.array([t1, t2, np.degrees(t3)])
        if any(not lo - 1e-9 <= v <= hi + 1e-9 for v, (lo, hi) in zip(a, LIMITS)):
            return None
        return a

    def body_to_leg(p, i):
        """A foot position in the body frame -> the same point in leg i's frame (Stage 5, body at home)."""
        mx, my, a = MOUNTS[i]
        dx, dy = p[0] - mx, p[1] - my
        c, s = np.cos(np.radians(a)), np.sin(np.radians(a))
        return np.array([c * dx + s * dy, -s * dx + c * dy, p[2]])

    def leg_phase(i, t, T, gait):
        """Leg i at time t (s) in a gait with period T (s) -> (in_stance, s): True/False, and progress s in [0, 1)."""
        beta, delta = GAITS[gait]
        phi = (t / T - delta[i]) % 1
        if phi < beta:
            return True, phi / beta
        return False, (phi - beta) / (1 - beta)

    def stance_step(p, v, w, dt):
        """A planted foot at p = (x, y, z) in the body frame, body moving at v = (vx, vy) mm/s and turning at w rad/s.
        Returns where the foot is dt seconds later, still in the body frame."""
        x, y, z = p
        return np.array([x - (v[0] - w * y) * dt, y - (v[1] + w * x) * dt, z])

    def swing_point(lift, aep, s, z0, h):
        """The swing at progress s in [0, 1]: from `lift` (where the foot left the ground) to `aep` (x, y of the next
        touch-down), z0 = ground height, h = lift height. Returns np.array([x, y, z])."""
        c = s - np.sin(2 * np.pi * s) / (2 * np.pi)
        x = lift[0] + c * (aep[0] - lift[0])
        y = lift[1] + c * (aep[1] - lift[1])
        z = z0 + h * (1 - np.cos(2 * np.pi * s)) / 2
        return np.array([x, y, z])

    class Walker:
        def __init__(self, gait="tripod"):
            self.gait = gait
            self.beta = GAITS[gait][0]
            self.T = PERIOD[gait]
            self.t = 0.0                          # gait clock (s)
            self.p0 = HOME_FEET.copy()            # home foot positions, body frame
            self.p = HOME_FEET.copy()             # where each foot is now
            self.lift = HOME_FEET.copy()          # where each foot last left the ground
            self.was_stance = [True] * 6          # was each leg in stance on the previous step?

        def step(self, vx, vy, w, dt):
            """Advance every foot by dt for body velocity (vx, vy) mm/s and turn rate w rad/s. Returns self.p."""
            k = self.beta * self.T / 2                       # half a stance, in seconds
            for i in range(6):
                stance, s = leg_phase(i, self.t, self.T, self.gait)
                x0, y0, z0 = self.p0[i]
                if stance:
                    self.p[i] = stance_step(self.p[i], (vx, vy), w, dt)
                    self.p[i][2] = z0                           # on the ground
                else:
                    if self.was_stance[i]:                      # it just lifted off: remember where
                        self.lift[i] = self.p[i].copy()
                    aep = (x0 + k * (vx - w * y0), y0 + k * (vy + w * x0))
                    self.p[i] = swing_point(self.lift[i], aep, s, z0, H_LIFT)
                self.was_stance[i] = stance
            self.t += dt
            return self.p

    def solve_frame(feet, prev, cap=100, dt=0.02):
        """feet: (6, 3) foot positions in the body frame; prev: the previous frame's 18 angles, or None.
        Returns (18 angles, None) or (None, a readable reason)."""
        out = []
        for i in range(6):
            a = ik(*body_to_leg(feet[i], i))
            if a is None:
                return None, f"{LEGS[i]} can't reach ({feet[i][0]:.0f}, {feet[i][1]:.0f}, {feet[i][2]:.0f})"
            out.extend(a)
        out = np.array(out)
        if prev is not None:
            speed = np.abs(out - np.asarray(prev)) / dt
            j = int(np.argmax(speed))
            if speed[j] > cap:
                return None, f"{LEGS[j // 3]} joint {j % 3 + 1} at {speed[j]:.0f}°/s > {cap}°/s"
        return out, None
    return GAITS, HOME_FEET, LIMITS, PERIOD, Walker, solve_frame


@app.cell(hide_code=True)
def _(mo, t):
    mo.vstack([mo.md(t("ex1_md")), mo.accordion({t("hint") + " 1": mo.md(t("ex1_h1")), t("hint") + " 2": mo.md(t("ex1_h2")), t("answer"): mo.md(t("ex1_a"))})])
    return


@app.cell
def _():
    PERIOD_MS = 20

    def frame_starts(work, method):
        """work[k] = how many ms frame k's work takes. method = "delay" or "alarm".
        Returns a list with the start time (ms) of every frame; frame 0 starts at 0."""
        starts = [0.0]
        for k in range(1, len(work)):
            if method == "delay":
                starts.append(starts[k - 1] + work[k - 1] + PERIOD_MS)
            else:
                starts.append(max(k * PERIOD_MS, starts[k - 1] + work[k - 1]))
        return starts

    def elapsed_us(now, then):
        """Both are readings of a 32-bit micros() counter (0 … 2**32 - 1).
        Returns now - then as a signed number of µs, correct even if the counter wrapped in between."""
        return ((now - then + 2**31) % 2**32) - 2**31
    return elapsed_us, frame_starts


@app.cell(hide_code=True)
def _(check, elapsed_us, frame_starts, mo, np, t):
    _w = [3.0] * 8
    _h = [3.0] * 8; _h[2] = 45.0
    _okF, _vF = check(lambda w, m: [round(float(x), 6) for x in frame_starts(w, m)][:8],
                      [((_w, "delay"), [0, 23, 46, 69, 92, 115, 138, 161], "3 ms each, delay"),
                       ((_w, "alarm"), [0, 20, 40, 60, 80, 100, 120, 140], "3 ms each, alarm"),
                       ((_h, "delay"), [0, 23, 46, 111, 134, 157, 180, 203], "hiccup in frame 2, delay"),
                       ((_h, "alarm"), [0, 20, 40, 85, 88, 100, 120, 140], "hiccup in frame 2, alarm")], tol=1e-6)
    _okE, _vE = check(elapsed_us, [((5000, 3000), 2000, "no wrap"),
                                   ((3000, 5000), -2000, "then is later"),
                                   ((200, 2**32 - 300), 500, "micros() wrapped"),
                                   ((4294967000, 19704), -20000, "page example: next wrapped, 20 ms to go")], tol=0)
    ok1 = _okF and _okE
    mo.vstack([mo.md("`frame_starts`"), _vF, mo.md("`elapsed_us`"), _vE, mo.md(t("ex1_after")) if ok1 else mo.md("")])
    return (ok1,)


@app.cell(hide_code=True)
def _(mo, t):
    mo.vstack([mo.md(t("ex2_md")), mo.accordion({t("hint") + " 1": mo.md(t("ex2_h1")), t("hint") + " 2": mo.md(t("ex2_h2")), t("answer"): mo.md(t("ex2_a"))})])
    return


@app.cell
def _():
    def pick_task(tasks):
        """tasks: a list of dicts like {"name": "control", "prio": 3, "ready": True}.
        Returns the name of the task the scheduler runs now, or "idle" if none is ready.
        If two ready tasks share the highest priority, pick the one listed first."""
        best = None
        for task in tasks:
            if task["ready"] and (best is None or task["prio"] > best["prio"]):
                best = task
        return "idle" if best is None else best["name"]
    return (pick_task,)


@app.cell(hide_code=True)
def _(check_text, mo, pick_task, t, verdict):
    def _sim(ctl_prio, comm_prio, busy=30.0, T=100.0, dt=0.1):
        """Replay the page's Step 5 timeline with the learner's scheduler. Returns (worst control jitter, rows)."""
        ctl_left, next_rel, started, job_left, jit, row = 0.0, 0.0, True, busy, 0.0, []
        for k in range(int(round(T / dt))):
            now = k * dt + 1e-9
            if now >= next_rel:
                ctl_left, next_rel, started = 3.0, next_rel + 20, False
            tasks = [{"name": "comm", "prio": comm_prio, "ready": now >= 5 and job_left > 1e-9},
                     {"name": "control", "prio": ctl_prio, "ready": ctl_left > 1e-9}]
            run = pick_task(tasks)
            if run == "control":
                if not started:
                    jit, started = max(jit, now - (next_rel - 20)), True
                ctl_left -= dt
            elif run == "comm":
                job_left -= dt
            row.append(run)
        return jit, row

    _okP, _vP = check_text(lambda ts: pick_task(ts), [
        (([{"name": "control", "prio": 3, "ready": True}, {"name": "comm", "prio": 2, "ready": True}],), "control", "both ready"),
        (([{"name": "control", "prio": 3, "ready": False}, {"name": "comm", "prio": 2, "ready": True}],), "comm", "control blocked"),
        (([{"name": "control", "prio": 3, "ready": False}, {"name": "comm", "prio": 2, "ready": False}],), "idle", "nobody ready"),
        (([{"name": "a", "prio": 1, "ready": True}, {"name": "b", "prio": 1, "ready": True}],), "a", "tie: first listed"),
        (([{"name": "report", "prio": 1, "ready": True}, {"name": "comm", "prio": 2, "ready": True}, {"name": "control", "prio": 3, "ready": False}],), "comm", "three tasks")])
    if _okP:
        _jh, _rh = _sim(3, 2)
        _jl, _rl = _sim(1, 2)
        _bar = lambda row: "".join({"control": "█", "comm": "▒", "idle": "·"}[row[k]] for k in range(0, len(row), 10))
        _ok2 = _jh < 0.2 and abs(_jl - 15) < 0.2
        ok2 = _ok2
        _view = mo.vstack([_vP, verdict(_ok2, [("✅ " if _ok2 else "❌ ") + t("sim_head"),
                                                t("sim_hi").format(j=_jh) + f"\n\n```\n{_bar(_rh)}\n```",
                                                t("sim_lo").format(j=_jl) + f"\n\n```\n{_bar(_rl)}\n```",
                                                t("sim_key")])])
    else:
        ok2, _view = False, _vP
    _view
    return (ok2,)


@app.cell(hide_code=True)
def _(mo, t):
    mo.vstack([mo.md(t("ex3_md")), mo.accordion({t("hint") + " 1": mo.md(t("ex3_h1")), t("hint") + " 2": mo.md(t("ex3_h2")), t("answer"): mo.md(t("ex3_a"))})])
    return


@app.cell
def _(np):
    def clamp_frame(prev, target, limits, max_step):
        """prev, target: 18 joint angles (deg); prev may be None (first frame).
        limits: [(lo, hi)] for joint 1, 2, 3 of a leg, the same for all six legs.
        max_step: largest allowed change per frame (deg).
        Returns (out, n): the 18 angles actually sent, and how many of them had to be changed."""
        target = np.asarray(target, dtype=float)
        out = target.copy()
        for j in range(18):
            lo, hi = limits[j % 3]
            v = target[j]
            if prev is not None:
                v = min(max(v, prev[j] - max_step), prev[j] + max_step)
            out[j] = min(max(v, lo), hi)
        n = int(np.sum(np.abs(out - target) > 1e-9))
        return out, n
    return (clamp_frame,)


@app.cell(hide_code=True)
def _(LIMITS, check, clamp_frame, mo, np, t):
    _home = np.array([0, 30, 105] * 6, dtype=float)
    _t1 = _home.copy(); _t1[0] = 10                       # coxa jumps 10°
    _t2 = _home.copy(); _t2[2] = 170                      # tibia past its limit
    _t3 = _home.copy(); _t3[4] = 31.5                     # small, allowed move
    _t4 = _home.copy(); _t4[3] = 60; _t4[5] = 10          # first frame, two joints out of range
    def _show(p, tg):
        out, n = clamp_frame(p, tg, LIMITS, 3.0)
        return tuple(float(v) for v in np.asarray(out, dtype=float)[:6].round(4)) + (n,)
    ok3, _v = check(_show, [((_home, _home), (0, 30, 105, 0, 30, 105, 0), "nothing to do"),
                            ((_home, _t1), (3, 30, 105, 0, 30, 105, 1), "coxa +10° in one frame"),
                            ((_home, _t3), (0, 30, 105, 0, 31.5, 105, 0), "femur +1.5°: allowed"),
                            ((_t2, _t2), (0, 30, 165, 0, 30, 105, 1), "tibia at 170°, already there"),
                            ((None, _t4), (0, 30, 105, 45, 30, 15, 2), "first frame, two joints out of range")], tol=1e-6)
    mo.vstack([mo.md(t("ex3_cols")), _v, mo.md(t("ex3_after")) if ok3 else mo.md("")])
    return (ok3,)


@app.cell(hide_code=True)
def _(mo, t):
    mo.vstack([mo.md(t("ex4_md")), mo.accordion({t("hint") + " 1": mo.md(t("ex4_h1")), t("hint") + " 2": mo.md(t("ex4_h2")), t("answer"): mo.md(t("ex4_a"))})])
    return


@app.cell
def _():
    TIMEOUT_MS = 300

    def next_state(state, event):
        """state: "RELAXED", "STANDUP", "RUN", "HOLD" or "HOMING".
        event: "A", "B", "standup_done", "ik_fail", "home_done" or "timeout".
        Returns the new state. Events that do not apply leave the state unchanged."""
        moves = {("RELAXED", "A"): "STANDUP", ("STANDUP", "standup_done"): "RUN", ("RUN", "ik_fail"): "HOLD",
                 ("HOLD", "A"): "HOMING", ("HOMING", "home_done"): "RUN"}
        return moves.get((state, event), state)

    def command_for(now_ms, last_rx_ms, cmd):
        """Layer 1. cmd = (vx, vy, w) from the newest valid command, received at last_rx_ms.
        Returns the command the walker should use now: cmd, or (0, 0, 0) once it is older than TIMEOUT_MS."""
        if now_ms - last_rx_ms > TIMEOUT_MS:
            return (0.0, 0.0, 0.0)
        return tuple(cmd)
    return command_for, next_state


@app.cell(hide_code=True)
def _(check, check_text, command_for, mo, next_state, t, verdict):
    _ok_s, _v_s = check_text(next_state, [(("RELAXED", "A"), "STANDUP"), (("STANDUP", "standup_done"), "RUN"), (("RUN", "ik_fail"), "HOLD"),
                                     (("HOLD", "A"), "HOMING"), (("HOMING", "home_done"), "RUN"), (("RUN", "timeout"), "RUN"),
                                     (("HOLD", "timeout"), "HOLD"), (("RELAXED", "ik_fail"), "RELAXED"), (("RUN", "A"), "RUN")])
    _ok_c, _v_c = check(command_for, [((1000, 990, (40, 0, 0.1)), (40, 0, 0.1), "fresh"),
                                      ((1300, 1000, (40, 0, 0.1)), (40, 0, 0.1), "exactly 300 ms old"),
                                      ((1301, 1000, (40, 0, 0.1)), (0, 0, 0), "301 ms old"),
                                      ((9000, 1000, (-20, 10, 0)), (0, 0, 0), "cable out for 8 s")], tol=1e-9)
    # rule 1: no automatic event may lead into a moving state from a still one
    _bad = []
    if _ok_s:
        for _s in ["RELAXED", "STANDUP", "RUN", "HOLD", "HOMING"]:
            for _e in ["timeout", "ik_fail", "home_done", "standup_done"]:
                _n = next_state(_s, _e)
                if _s in ("RELAXED", "HOLD") and _n != _s:
                    _bad.append(f"{_s} --{_e}--> {_n}")
    _ok_r = _ok_s and not _bad
    ok4 = _ok_s and _ok_c and _ok_r
    mo.vstack([mo.md("`next_state`"), _v_s, mo.md("`command_for`"), _v_c,
               verdict(_ok_r, [("✅ " if _ok_r else "❌ ") + t("rule_check")] + _bad) if _ok_s else mo.md("")])
    return (ok4,)


@app.cell(hide_code=True)
def _(mo, t):
    loss = mo.ui.slider(0, 50, value=10, step=5, label=t("r_loss"), show_value=True)
    unplug = mo.ui.slider(1.0, 5.0, value=3.0, step=0.5, label=t("r_unplug"), show_value=True)
    mo.vstack([mo.md(t("r1_md")), mo.hstack([loss, unplug], wrap=True)])
    return loss, unplug


@app.cell(hide_code=True)
def _(HOME_FEET, LIMITS, Walker, clamp_frame, command_for, loss, mo, next_state, np, ok1, ok2, ok3, ok4, player, solve_frame, t, unplug):
    def _robot(p_loss, t_unplug, dt=0.02, T_end=6.5):
        rng = np.random.default_rng(1)
        w = Walker("tripod")
        state, last_rx, cmd_rx, v, prev = "RUN", 0.0, (40.0, 0.0, 0.0), 0.0, np.array([0, 30, 105] * 6, dtype=float)
        frames, poses, labels, B, clamps, stopped_at, lost, noticed = [], [], [], np.zeros(2), 0, None, 0, None
        for k in range(int(T_end / dt)):
            now = k * dt * 1000
            if k % 2 == 0 and now < t_unplug * 1000:              # the laptop sends at 25 Hz until the cable is pulled
                if rng.random() >= p_loss:
                    last_rx = now
                else:
                    lost += 1
            c = command_for(now, last_rx, cmd_rx)
            target_v = c[0]
            if noticed is None and now >= t_unplug * 1000 and target_v == 0:
                noticed = now / 1000
            v += float(np.clip(target_v - v, -60 * dt, 60 * dt))   # a gentle ramp, like the gamepad's
            if stopped_at is None:
                feet = np.array(w.step(v, 0, 0, dt), dtype=float)
                if v <= 0.05 and np.max(np.abs(feet - HOME_FEET)) < 0.5:
                    stopped_at = k * dt                              # every foot home and down: stand still
            else:
                feet = HOME_FEET.copy()
            a, why = solve_frame(feet, None)
            if a is None:
                state = next_state(state, "ik_fail")
                a = prev
            out, n = clamp_frame(prev, a, LIMITS, 3.0)
            clamps += n
            prev = out
            B = B + np.array([v * dt, 0.0])
            frames.append([[round(float(v), 2) for v in out[3 * i: 3 * i + 3]] for i in range(6)]); poses.append((round(B[0], 1), round(B[1], 1), 0, 0, 0, 0))
            age = now - last_rx
            labels.append(f"t = {k * dt:4.2f} s   {state}   " + ("🔌 cable out   " if now >= t_unplug * 1000 else "") +
                          f"last command {age:4.0f} ms ago   " + ("■ standing" if stopped_at is not None else f"v = {v:4.1f} mm/s"))
        return frames, poses, labels, clamps, stopped_at, lost, noticed

    if not (ok1 and ok2 and ok3 and ok4):
        _out = mo.callout(mo.md("🔒 " + t("r_locked")), kind="neutral")
    else:
        _f, _p, _l, _c, _st, _lost, _nt = _robot(loss.value / 100, unplug.value)
        _cfg = {"mode": "walk", "fps": 25, "span": 760, "angles": _f[::2], "poses": [list(q) for q in _p[::2]], "labels": _l[::2]}
        _msg = (t("r1_done").format(u=unplug.value, s=_st, d=(_nt or 0) - unplug.value, c=_c, n=_lost) if _st is not None and _st > unplug.value
                else t("r1_false").format(s=_st, n=_lost) if _st is not None else t("r1_never"))
        _out = mo.vstack([player(_cfg, 420), mo.callout(mo.md(_msg), kind="success" if _st is not None and _st > unplug.value else "warn")])
    _out
    return


@app.cell(hide_code=True)
def _(mo, t):
    mo.md(t("robot_md"))
    return


@app.cell(hide_code=True)
def _(mo, t):
    mo.md(t("outro"))
    return


@app.cell(hide_code=True)
def _(mo, np, t):
    def _fmt(v):
        if v is None:
            return "None"
        if isinstance(v, str):
            return v
        if isinstance(v, (bool, np.bool_)):
            return str(bool(v))
        if isinstance(v, (tuple, list)) and any(isinstance(x, (bool, np.bool_)) for x in v):
            return "(" + ", ".join(_fmt(x) for x in v) + ")"
        try:
            a = np.asarray(v, dtype=float)
        except (TypeError, ValueError):
            return str(v)
        num = lambda x: "0" if abs(x) < 5e-10 else f"{x:.6g}"
        return num(float(a)) if a.ndim == 0 else "[" + ", ".join(num(float(x)) for x in a.ravel()) + "]"

    def check(fn, cases, tol=0.01, radians_hint=False):
        """Run fn on each case and compare with the expected value.
        A case is (args, expected) or (args, expected, label). Expected None means 'should return None'."""
        rows, passed, rad = [], 0, False
        for case in cases:
            args, exp = case[0], case[1]
            label = case[2] if len(case) > 2 else ", ".join(str(a) for a in args)
            try:
                got = fn(*args)
            except Exception as e:
                got = f"error: {type(e).__name__}: {e}"
            ok = False
            if isinstance(got, str):
                pass
            elif exp is None:
                ok = got is None
            elif got is not None:
                try:
                    g = np.atleast_1d(np.asarray(got, dtype=float))
                    e = np.atleast_1d(np.asarray(exp, dtype=float))
                    ok = g.shape == e.shape and bool(np.all(np.abs(g - e) <= tol))
                    if radians_hint and g.shape == e.shape and np.all(np.abs(np.degrees(g) - e) <= tol) and np.any(np.abs(e) > tol):
                        rad = True
                except (TypeError, ValueError):
                    ok = False
            passed += ok
            rows.append((label, _fmt(exp), _fmt(got), "✓" if ok else "✗"))
        all_ok = passed == len(cases)
        table = t("th") + "\n|---|---|---|---|\n" + "\n".join(f"| `{a}` | `{e}` | `{g}` | {m} |" for a, e, g, m in rows)
        if all_ok:
            head = "✅ " + t("pass").format(n=len(cases))
        elif all(r[2] == "None" for r in rows):
            head = "✏️ " + t("not_started")
        else:
            head = "❌ " + t("fail").format(p=passed, n=len(cases))
            if rad:
                head += "  \n💡 " + t("rad_hint")
        kind = "success" if all_ok else ("neutral" if head.startswith("✏️") else "danger")
        return all_ok, mo.callout(mo.md(head + "\n\n" + table), kind=kind)

    def verdict(ok, lines):
        """A callout for checks that are not a simple table."""
        return mo.callout(mo.md("\n\n".join(lines)), kind="success" if ok else "danger")
    return check, verdict


@app.cell(hide_code=True)
def _(mo, t):
    def check_text(fn, cases):
        """Like check(), for functions that return words: exact match."""
        rows, passed = [], 0
        for case in cases:
            args, exp = case[0], case[1]
            label = case[2] if len(case) > 2 else ", ".join(str(a) for a in args)
            try:
                got = fn(*args)
            except Exception as e:
                got = f"error: {type(e).__name__}: {e}"
            ok = got == exp
            passed += ok
            rows.append((label, exp, got, "✓" if ok else "✗"))
        all_ok = passed == len(cases)
        table = t("th") + "\n|---|---|---|---|\n" + "\n".join(f"| `{a}` | `{e}` | `{g}` | {m} |" for a, e, g, m in rows)
        if all_ok:
            head = "✅ " + t("pass").format(n=len(cases))
        elif all(r[2] is None for r in rows):
            head = "✏️ " + t("not_started")
        else:
            head = "❌ " + t("fail").format(p=passed, n=len(cases))
        kind = "success" if all_ok else ("neutral" if head.startswith("✏️") else "danger")
        return all_ok, mo.callout(mo.md(head + "\n\n" + table), kind=kind)
    return (check_text,)


@app.cell(hide_code=True)
def _(json, mo):
    HEXVIEW_JS = r"""/* HexView: tiny 3D-ish renderer for the Macaroon hexapod (shared by site + notebook). */
const HX = (() => {
  const L1 = 62, L2 = 76, L3 = 132, D2R = Math.PI / 180;
  const LEGS = [ // R1 R2 R3 L1 L2 L3 : mount (mm), alpha (deg)
    { n: 'R1', m: [85.2, -49.2], a: -30 }, { n: 'R2', m: [0, -98.4], a: -90 }, { n: 'R3', m: [-85.2, -49.2], a: -150 },
    { n: 'L1', m: [85.2, 49.2], a: 30 }, { n: 'L2', m: [0, 98.4], a: 90 }, { n: 'L3', m: [-85.2, 49.2], a: 150 }];
  const COLORS = ['#e65546', '#f09632', '#cdaa28', '#3c82dc', '#3cafaa', '#8264d2'];
  // reference ik in leg frame (knee-up), returns [t1,t2,t3] deg or null
  function ik(x, y, z) {
    const t1 = Math.atan2(y, x) / D2R, u = Math.hypot(x, y) - L1, D = Math.hypot(u, z);
    const c = (D * D - L2 * L2 - L3 * L3) / (2 * L2 * L3);
    if (Math.abs(c) > 1) return null;
    const t3 = Math.acos(c);
    const t2 = Math.atan2(z, u) + Math.atan2(L3 * Math.sin(t3), L2 + L3 * Math.cos(t3));
    const r = [t1, t2 / D2R, t3 / D2R];
    if (Math.abs(r[0]) > 45 || Math.abs(r[1]) > 75 || r[2] < 15 || r[2] > 165) return null;
    return r;
  }
  // leg-frame points for angles
  function legPts(t) {
    const c1 = Math.cos(t[0] * D2R), s1 = Math.sin(t[0] * D2R), t2 = t[1] * D2R, t23 = (t[1] - t[2]) * D2R;
    const rk = L1 + L2 * Math.cos(t2), zk = L2 * Math.sin(t2), rt = rk + L3 * Math.cos(t23), zt = zk + L3 * Math.sin(t23);
    return [[0, 0, 0], [L1 * c1, L1 * s1, 0], [rk * c1, rk * s1, zk], [rt * c1, rt * s1, zt]];
  }
  function rot(rpy) { // R = Rz(yaw) Ry(pitch) Rx(roll)
    const [r, p, y] = rpy.map(v => v * D2R), cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]];
  }
  const mul = (R, v) => [R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2], R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2], R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2]];
  const mulT = (R, v) => [R[0][0] * v[0] + R[1][0] * v[1] + R[2][0] * v[2], R[0][1] * v[0] + R[1][1] * v[1] + R[2][1] * v[2], R[0][2] * v[0] + R[1][2] * v[1] + R[2][2] * v[2]];
  // body -> world for pose [x,y,z,roll,pitch,yaw]
  function legWorld(leg, t, pose) {
    const R = rot(pose.slice(3)), ca = Math.cos(leg.a * D2R), sa = Math.sin(leg.a * D2R);
    return legPts(t).map(p => { const b = [leg.m[0] + ca * p[0] - sa * p[1], leg.m[1] + sa * p[0] + ca * p[1], p[2]]; const w = mul(R, b); return [w[0] + pose[0], w[1] + pose[1], w[2] + pose[2]]; });
  }
  const HOME_H = 89.5;
  const FEET = LEGS.map(l => { const ca = Math.cos(l.a * D2R), sa = Math.sin(l.a * D2R); return [l.m[0] + 162 * ca, l.m[1] + 162 * sa, -HOME_H]; });
  function danceT(t) { // body pose at time t (s), same as notebook's dance()
    const w = 2 * Math.PI / 6;
    return [20 * Math.sin(w * t), 18 * Math.sin(2 * w * t), 12 * Math.sin(1.5 * w * t), 5 * Math.sin(w * t + 1), 5 * Math.sin(2 * w * t), 8 * Math.sin(w * t)];
  }
  function bodyIK(pose) { // world feet -> leg-frame targets -> ik
    const R = rot(pose.slice(3));
    return LEGS.map((l, i) => {
      const pb = mulT(R, [FEET[i][0] - pose[0], FEET[i][1] - pose[1], FEET[i][2] - pose[2]]);
      const dx = pb[0] - l.m[0], dy = pb[1] - l.m[1], ca = Math.cos(l.a * D2R), sa = Math.sin(l.a * D2R);
      return ik(ca * dx + sa * dy, -sa * dx + ca * dy, pb[2]);
    });
  }
  // draw one frame. opts: {legs: indices, pose, angles:[[t1,t2,t3]|null...], trails, marks, gridOff, under, az, el, scale, body}
  function draw(ctx, W, H, o, col) {
    const az = o.az, el = o.el, s = o.scale, cx = W / 2 + (o.ox || 0), cy = H * (o.cy || 0.62);
    const P = p => { const xr = p[0] * Math.cos(az) - p[1] * Math.sin(az), yr = p[0] * Math.sin(az) + p[1] * Math.cos(az); return [cx + s * xr, cy - s * ((p[2] + (o.ground || HOME_H)) * Math.cos(el) + yr * Math.sin(el))]; };
    ctx.clearRect(0, 0, W, H);
    // ground grid
    ctx.strokeStyle = col.grid; ctx.lineWidth = 1;
    const g = o.gridR || 360, gz = -(o.ground || HOME_H), go = o.gridOff || [0, 0]; // gridOff scrolls the grid (follow camera)
    const gx = ((go[0] % 40) + 40) % 40, gy = ((go[1] % 40) + 40) % 40;
    for (let k = -g - 40; k <= g; k += 40) {
      const x = k + gx, y = k + gy; let a, b;
      if (x >= -g && x <= g) { a = P([x, -g, gz]); b = P([x, g, gz]); ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); }
      if (y >= -g && y <= g) { a = P([-g, y, gz]); b = P([g, y, gz]); ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); }
    }
    // marks: ground points such as footprints, [x, y, z, alpha]
    (o.marks || []).forEach(m => { const q = P(m); ctx.globalAlpha = m[3] == null ? 0.5 : m[3]; ctx.fillStyle = o.markColor || col.muted; ctx.beginPath(); ctx.ellipse(q[0], q[1], 5, 2.6, 0, 0, 7); ctx.fill(); });
    ctx.globalAlpha = 1;
    if (o.under) o.under(ctx, P); // extra ground drawing, below the robot
    // trails
    (o.trails || []).forEach((tr, i) => { if (!tr || tr.length < 2) return; ctx.strokeStyle = o.trailColor || col.accent; ctx.lineWidth = 2.5; ctx.beginPath(); tr.forEach((p, j) => { const q = P(p); j ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]); }); ctx.stroke(); });
    (o.targets || []).forEach(tr => { if (!tr || tr.length < 2) return; ctx.strokeStyle = col.muted; ctx.setLineDash([4, 4]); ctx.lineWidth = 1.2; ctx.beginPath(); tr.forEach((p, j) => { const q = P(p); j ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]); }); ctx.stroke(); ctx.setLineDash([]); });
    const legs = o.legDefs || o.legs.map(i => LEGS[i]);
    const pts = legs.map((l, k) => o.angles[k] ? legWorld(l, o.angles[k], o.pose) : null);
    // body
    if (o.body) {
      const R = rot(o.pose.slice(3)), order = [0, 1, 2, 5, 4, 3];
      ctx.fillStyle = col.body; ctx.strokeStyle = col.ink; ctx.lineWidth = 1.5; ctx.beginPath();
      order.forEach((i, j) => { const b = mul(R, [LEGS[i].m[0], LEGS[i].m[1], 0]); const q = P([b[0] + o.pose[0], b[1] + o.pose[1], b[2] + o.pose[2]]); j ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]); });
      ctx.closePath(); ctx.fill(); ctx.stroke();
      const nose = mul(R, [70, 0, 0]), q0 = P([o.pose[0], o.pose[1], o.pose[2]]), q1 = P([nose[0] + o.pose[0], nose[1] + o.pose[1], nose[2] + o.pose[2]]);
      ctx.strokeStyle = col.ink; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(q0[0], q0[1]); ctx.lineTo(q1[0], q1[1]); ctx.stroke();
    }
    pts.forEach((p, k) => {
      if (!p) return; const c = o.legColor ? o.legColor : COLORS[o.legs ? o.legs[k] : 0];
      const sh = P([p[3][0], p[3][1], -(o.ground || HOME_H)]); ctx.fillStyle = col.grid; ctx.beginPath(); ctx.ellipse(sh[0], sh[1], 7, 3, 0, 0, 7); ctx.fill();
      ctx.strokeStyle = c; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
      [[0, 1, 5], [1, 2, 7], [2, 3, 5]].forEach(([a, b, w]) => { const qa = P(p[a]), qb = P(p[b]); ctx.lineWidth = w; ctx.beginPath(); ctx.moveTo(qa[0], qa[1]); ctx.lineTo(qb[0], qb[1]); ctx.stroke(); });
      ctx.fillStyle = col.ink; p.slice(0, 3).forEach(pp => { const q = P(pp); ctx.beginPath(); ctx.arc(q[0], q[1], 3.5, 0, 7); ctx.fill(); });
      const qt = P(p[3]); ctx.fillStyle = c; ctx.beginPath(); ctx.arc(qt[0], qt[1], 4.5, 0, 7); ctx.fill();
    });
    return pts;
  }
  return { L1, L2, L3, LEGS, COLORS, FEET, ik, legPts, legWorld, rot, danceT, bodyIK, draw, HOME_H };
})();
"""

    def player(cfg, height=400):
        """Animate the leg or the hexapod from joint angles (the JS only does forward kinematics).
        cfg: mode 'leg' | 'hex' | 'walk', angles per frame, optional poses / target / prints, fps."""
        html = """<!doctype html><html><head><meta charset='utf-8'><style>
        :root{--ink:#16202a;--muted:#5b6875;--grid:#e4e9ee;--accent:#d9771f;--body:#e9edf1;--bg:#fff}
        @media (prefers-color-scheme: dark){:root{--ink:#e3e9ef;--muted:#98a5b2;--grid:#26313c;--accent:#f0954a;--body:#26323e;--bg:#17202a}}
        html,body{margin:0;background:var(--bg);font:12px monospace;color:var(--muted)}
        canvas{width:100%;height:calc(100vh - 6px);display:block;cursor:grab;touch-action:none}
        #lbl{position:absolute;left:10px;top:8px;white-space:pre}</style></head><body><div id='lbl'></div><canvas id='c'></canvas><script>"""
        html += HEXVIEW_JS
        html += "\nconst CFG=" + json.dumps(cfg) + ";\n"
        html += r"""
        const cv=document.getElementById('c'),ctx=cv.getContext('2d'),lbl=document.getElementById('lbl');
        const css=n=>getComputedStyle(document.documentElement).getPropertyValue(n).trim();
        const C={ink:css('--ink'),muted:css('--muted'),grid:css('--grid'),accent:css('--accent'),body:css('--body')};
        function fit(){const r=cv.getBoundingClientRect();cv.width=r.width*devicePixelRatio;cv.height=r.height*devicePixelRatio;}
        fit();addEventListener('resize',fit);
        let az=CFG.mode==='leg'?-0.55:-0.75,lx=null;
        cv.onpointerdown=e=>{lx=e.clientX;cv.setPointerCapture(e.pointerId)};cv.onpointermove=e=>{if(lx!=null){az+=(e.clientX-lx)*0.01;lx=e.clientX}};cv.onpointerup=()=>lx=null;
        const N=CFG.angles.length,trail=[],t0=performance.now(),LEG=[{m:[0,0],a:0}],ZERO=[0,0,0,0,0,0];
        function frame(now){
          const k=N>1?Math.max(0,Math.floor((now-t0)/1000*CFG.fps))%N:0;
          if(k===0&&trail.length>N/2)trail.length=0;
          const s=Math.min(cv.width,cv.height*1.35)/(CFG.mode==='leg'?230:(CFG.span||620));
          if(CFG.mode==='leg'){
            const pts=HX.draw(ctx,cv.width,cv.height,{legDefs:LEG,angles:CFG.angles[k],pose:ZERO,az,el:0.55,scale:s,body:false,ox:-s*95,cy:CFG.cy||0.78,gridR:200,
              trails:[trail],targets:CFG.target?[CFG.target.concat([CFG.target[0]])]:[]},C);
            if(pts[0]&&CFG.target)trail.push(pts[0][3]);
            lbl.textContent=(CFG.labels?CFG.labels[k]:'frame '+k+'/'+N)+(CFG.angles[k][0]?'':'  ✗ None');
          }else if(CFG.mode==='walk'){
            const P=CFG.poses[k],bx=P[0],by=P[1],marks=[];
            (CFG.prints||[]).forEach(q=>{if(q[2]<=k)marks.push([q[0]-bx,q[1]-by,-HX.HOME_H,0.55])});
            HX.draw(ctx,cv.width,cv.height,{legs:[0,1,2,3,4,5],angles:CFG.angles[k],pose:[0,0,P[2],P[3],P[4],P[5]],az,el:0.5,scale:s,body:true,cy:0.62,
              marks,gridOff:[-bx,-by],gridR:440},C);
            lbl.textContent=(CFG.labels?CFG.labels[k]:'');
          }else{
            HX.draw(ctx,cv.width,cv.height,{legs:[0,1,2,3,4,5],angles:CFG.angles[k],pose:CFG.poses?CFG.poses[k]:ZERO,az,el:0.5,scale:s,body:true,cy:0.62,
              legColor:CFG.legColor||null},C);
            lbl.textContent=CFG.labels?CFG.labels[k]:(N>1?'t = '+(k/CFG.fps).toFixed(2)+' s':'');
          }
          requestAnimationFrame(frame);
        }
        requestAnimationFrame(frame);
        </script></body></html>"""
        return mo.iframe(html, height=f"{height}px")
    return (player,)


@app.cell(hide_code=True)
def _():
    TEXT = {
        "en": {
            "hint": 'Hint',
            "answer": 'Answer (try the hints first!)',
            "th": '| input | expected | yours | |',
            "pass": 'All {n} tests passed.',
            "fail": '{p}/{n} tests passed.',
            "not_started": 'Not started yet: write your code in the cell above and run it.',
            "rad_hint": 'Your numbers look like **radians**. Convert with `np.degrees(...)`.',
            "all_unlocked": 'All checkpoints passed. The reward is unlocked below!',
            "locked_n": '{n} checkpoint(s) left before the reward unlocks.',
            "r_locked": 'Locked. Pass all checkpoints above to unlock.',
            "crumb": 'Stage 7 · Real-time on ESP32 · practice',
            "intro": """# Every 20 ms, no excuses

This notebook goes with the [Stage 7 page](../index.html). The firmware itself is C++, but every idea in it is small enough to write as a Python function first, which is exactly how we built ours: Python as the answer key, C++ as the copy.

Edit the cells marked ✏️; the checker under each one turns green when your code is right. Hints open one at a time.""",
            "given_md": """## Given: the walker from Stage 6

The cell below is Stage 6’s reference code: the gait table, `ik`, the `Walker` and `solve_frame`. You do not need to change it. The reward at the end runs it inside the safety layer you build here.""",
            "ex1_md": """## ✏️ 1 · A steady clock

**`frame_starts(work, method)`** returns the start time of every frame (in ms) when frame k’s work takes `work[k]` ms and the period is 20 ms. Frame 0 starts at 0.

- `"delay"`: after the work, wait 20 ms. So the next start is the previous start + the previous work + 20.
- `"alarm"`: frame k should start at k × 20. It starts then, unless the previous frame is still busy; in that case it starts the moment the previous one finishes.

**`elapsed_us(now, then)`** returns `now − then` for two readings of a 32-bit µs counter, as a **signed** number, correct even when the counter wrapped from 2³² − 1 back to 0 in between.""",
            "ex1_h1": 'Alarm: “the later of two times”, the planned one `k * PERIOD_MS` and the moment the last frame finished `starts[k - 1] + work[k - 1]`. That is `max(...)`.',
            "ex1_h2": 'The C trick “subtract as unsigned, read as signed” in Python: shift by 2³¹ before taking `% 2**32`, then shift back: `((now - then + 2**31) % 2**32) - 2**31`.',
            "ex1_a": """```python
if method == "delay":
    starts.append(starts[k - 1] + work[k - 1] + PERIOD_MS)
else:
    starts.append(max(k * PERIOD_MS, starts[k - 1] + work[k - 1]))

# elapsed_us
return ((now - then + 2**31) % 2**32) - 2**31
```""",
            "ex1_after": 'Look at the hiccup rows. With **delay**, the 45 ms frame pushes every later frame 42 ms late, forever. With the **alarm**, frame 3 starts late (85 ms), frame 4 follows right after (88 ms) and by frame 5 the loop is back on the grid at 100 ms. That catching-up is what `vTaskDelayUntil` does.',
            "ex2_md": """## ✏️ 2 · The scheduler’s one rule

**`pick_task(tasks)`** gets every task as a dict with its `name`, its priority `prio` (bigger = more urgent) and whether it is `ready`. Return the name of the task the scheduler runs: the ready task with the highest priority, `"idle"` if no task is ready, and the first one listed if two ready tasks tie.

The checker then replays the page’s Step 5 timeline with **your** rule, both ways round.""",
            "ex2_h1": 'Loop over the tasks and remember the best ready one so far. Only replace it when a new one has a strictly **higher** `prio`; that is what makes the first-listed one win a tie.',
            "ex2_h2": 'Start with `best = None`. A task beats `best` if it is ready and (`best is None` or its prio is bigger). At the end return `"idle"` if `best` is still `None`.',
            "ex2_a": """```python
best = None
for task in tasks:
    if task["ready"] and (best is None or task["prio"] > best["prio"]):
        best = task
return "idle" if best is None else best["name"]
```""",
            "sim_head": 'Your scheduler replaying Step 5 (control: 3 ms every 20 ms; comm: a 30 ms job from t = 5 ms). One character = 1 ms: █ control, ▒ comm, · idle.',
            "sim_hi": 'Control priority 3, comm 2: worst control jitter **{j:.1f} ms**.',
            "sim_lo": 'Control priority 1, comm 2: worst control jitter **{j:.1f} ms**.',
            "sim_key": 'Same tasks, same work; only the priorities changed. That is why the control task gets the highest priority in our firmware.',
            "ex3_md": """## ✏️ 3 · Layer 3: the output clamp

**`clamp_frame(prev, target, limits, max_step)`** is the last check before the servos. For each of the 18 joints `j`:

1. if there is a previous frame, keep the change within ±`max_step`: the value must stay between `prev[j] − max_step` and `prev[j] + max_step`;
2. then keep it inside the joint’s own range `limits[j % 3]` (joint 1, 2 or 3 of its leg).

Fill in `out`. The counting at the end is already written: a joint counts as clamped if its value had to change.""",
            "ex3_h1": '`min(max(v, lo), hi)` keeps v inside [lo, hi]. Use it twice: once with the step window around `prev[j]`, once with the joint’s range.',
            "ex3_h2": 'Order matters a little: the range is applied **last**, so the angle sent to the servo is always inside the range, even if the previous frame was not.',
            "ex3_a": """```python
for j in range(18):
    lo, hi = limits[j % 3]
    v = target[j]
    if prev is not None:
        v = min(max(v, prev[j] - max_step), prev[j] + max_step)
    out[j] = min(max(v, lo), hi)
```""",
            "ex3_cols": 'The checker shows leg R1’s three angles, leg R2’s three angles, and the clamp count.',
            "ex3_after": 'In the firmware the count is not thrown away: it is added up and sent back with the other statistics every 10 s. A clamp count that is not 0 means a bug somewhere above, even though the robot kept moving safely.',
            "ex4_md": """## ✏️ 4 · Layers 1 and 2: the safety state machine

**`next_state(state, event)`** implements the page’s Step 8 diagram:

| from | event | to |
|---|---|---|
| RELAXED | `"A"` | STANDUP |
| STANDUP | `"standup_done"` | RUN |
| RUN | `"ik_fail"` | HOLD |
| HOLD | `"A"` | HOMING |
| HOMING | `"home_done"` | RUN |

Any other combination leaves the state unchanged. (A timeout does not change the state: layer 1 works through the command, below.)

**`command_for(now_ms, last_rx_ms, cmd)`** is layer 1: return the newest command `cmd` while it is at most `TIMEOUT_MS` = 300 ms old, otherwise `(0, 0, 0)`.""",
            "ex4_h1": 'A dict whose keys are `(state, event)` pairs and whose values are the new states. `moves.get(key, state)` returns the state unchanged when the pair is not in the table.',
            "ex4_h2": '“Older than 300 ms” means `now_ms - last_rx_ms > TIMEOUT_MS`. Exactly 300 ms is still fresh.',
            "ex4_a": """```python
moves = {("RELAXED", "A"): "STANDUP", ("STANDUP", "standup_done"): "RUN", ("RUN", "ik_fail"): "HOLD",
         ("HOLD", "A"): "HOMING", ("HOMING", "home_done"): "RUN"}
return moves.get((state, event), state)

# command_for
if now_ms - last_rx_ms > TIMEOUT_MS:
    return (0.0, 0.0, 0.0)
return tuple(cmd)
```""",
            "rule_check": 'Rule 1 checked: no automatic event (timeout, ik_fail, home_done, standup_done) moves a still robot (RELAXED or HOLD) into another state.',
            "r1_md": """## ★ Reward · Pull the cable

The simulated robot walks forward at 40 mm/s. The laptop sends a command 25 times a second over a link that loses some packets. At the time you choose, the cable is pulled. Every frame goes through **your** `command_for`, `next_state` and `clamp_frame` (3° per frame, the joint limits). Drag to turn the view.""",
            "r_loss": 'packets lost (%)',
            "r_unplug": 'pull the cable at (s)',
            "r1_done": 'The cable came out at **{u:.1f} s**. Your layer 1 noticed **{d:.2f} s** later and switched the command to zero; the walker slowed down, let every swinging leg land on its home spot, and the robot was standing still at **{s:.2f} s**. Clamps: **{c}**. Packets lost before the unplug: {n}, none of which stopped it.',
            "r1_false": 'The robot stopped at {s:.2f} s, **before** the cable was pulled: {n} lost packets in a row looked like a disconnect. Lower the loss rate, or think about what a longer timeout would cost.',
            "r1_never": 'The robot never stopped. Check that `command_for` returns (0, 0, 0) once the last command is old.',
            "robot_md": """## 🤖 Bonus · On the real robot

The Stage 7 firmware lives in `code/firmware/hexapod/`. With the robot **in the air** (on a box, feet off the table):

1. Save your working messenger firmware first, so you can always flash it back.
2. Flash `hexapod.ino` (Arduino IDE, board “ESP32 Dev Module”), then run `python3 esp_teleop.py` and press A: the servos switch on one by one and the robot stands.
3. Walk with the stick, then pull the USB cable. Film it: within about half a second the robot should start settling (no new steps forward), and a few seconds later every leg should be down and still.
4. Every 10 s the firmware prints a statistics line: frames, overruns, the worst frame time, clamps, IK failures, bad lines. On ours: 0 overruns, worst ≈ 4.1 ms.""",
            "outro": """## What you just learned
- **Alarm clock, not delay:** plan each frame at k × 20 ms and the errors never pile up; compare times as signed differences so the 71.6-minute wrap cannot fool you.
- **The scheduler’s rule:** the highest-priority ready task runs. Give control the top priority and let it sleep, and its timing stops depending on anything else.
- **Layers of safety**, each with one job: timeout → stand, IK failure → hold, clamp → count, watchdog → restart. Automatic changes only ever go towards safety.

**Next: Stage 8 · Sensing the body.** The robot can now think for itself. Next it learns to feel: which way is down, how far it has turned, and when a leg touches something.""",
        },
        "zh": {
            "hint": '提示',
            "answer": '答案（先试试提示！）',
            "th": '| 输入 | 期望 | 你的 | |',
            "pass": '{n} 个测试全部通过。',
            "fail": '通过 {p}/{n} 个测试。',
            "not_started": '还没开始：在上面的格子里写代码并运行。',
            "rad_hint": '你的数看起来是**弧度**。用 `np.degrees(...)` 转换。',
            "all_unlocked": '所有检查点都通过了，下面的奖励已解锁！',
            "locked_n": '还剩 {n} 个检查点，通过后解锁奖励。',
            "r_locked": '未解锁。先通过上面所有检查点。',
            "crumb": '阶段 7 · ESP32 实时控制 · 练习',
            "intro": """# 每 20 ms 一次，一次都不能误

这个 notebook 配合[阶段 7 页面](../index.html)。固件本身是 C++，但其中每个思想都小到可以先写成一个 Python 函数，我们自己就是这样做的：Python 是标准答案，C++ 是照着抄的版本。

编辑标有 ✏️ 的格子；每个格子下面的检查器在你写对时变绿。提示一次打开一条。""",
            "given_md": """## 已给出：阶段 6 的 Walker

下面这个格子是阶段 6 的参考代码：步态表、`ik`、`Walker` 和 `solve_frame`。你不需要改它。最后的奖励会把它放进你在这里写的安全层里运行。""",
            "ex1_md": """## ✏️ 1 · 稳定的时钟

**`frame_starts(work, method)`** 返回每一帧的开始时刻（ms）：第 k 帧的工作要 `work[k]` ms，周期 20 ms，第 0 帧在 0 时刻开始。

- `"delay"`：工作完再等 20 ms。所以下一帧开始 = 上一帧开始 + 上一帧工作 + 20。
- `"alarm"`：第 k 帧计划在 k × 20 开始。到点就开始，除非上一帧还没做完；那样的话，上一帧一做完就马上开始。

**`elapsed_us(now, then)`** 对 32 位微秒计数器的两次读数返回 `now − then`，结果是**有符号**数，即使中间计数器从 2³² − 1 溢出回 0 也要正确。""",
            "ex1_h1": '闹钟：取两个时刻里“较晚的那个”：计划时刻 `k * PERIOD_MS`，和上一帧做完的时刻 `starts[k - 1] + work[k - 1]`。也就是 `max(...)`。',
            "ex1_h2": 'C 语言里“按无符号相减、按有符号解读”的技巧，用 Python 写：先加 2³¹ 再 `% 2**32`，最后减回去：`((now - then + 2**31) % 2**32) - 2**31`。',
            "ex1_a": """```python
if method == "delay":
    starts.append(starts[k - 1] + work[k - 1] + PERIOD_MS)
else:
    starts.append(max(k * PERIOD_MS, starts[k - 1] + work[k - 1]))

# elapsed_us
return ((now - then + 2**31) % 2**32) - 2**31
```""",
            "ex1_after": '看有卡顿的两行。用 **delay** 时，那一帧 45 ms 让之后每一帧都永远晚 42 ms。用**闹钟**时，第 3 帧晚开始（85 ms），第 4 帧紧跟着（88 ms），到第 5 帧已经回到 100 ms 的网格上。这种“追回来”正是 `vTaskDelayUntil` 做的事。',
            "ex2_md": """## ✏️ 2 · 调度器的唯一规则

**`pick_task(tasks)`** 拿到的每个 task 是一个 dict：名字 `name`、优先级 `prio`（越大越急）、是否 `ready`。返回调度器要运行的 task 名字：Ready 的 task 里优先级最高的；没有 Ready 的就返回 `"idle"`；两个 Ready 的 task 优先级相同时，取列表里靠前的那个。

检查器随后会用**你的**规则重放页面第 5 步的时间线，两种优先级各一次。""",
            "ex2_h1": '遍历所有 task，记住到目前为止最好的那个 Ready 的。只有新的 task 优先级**严格更高**时才替换；这样平局时靠前的会赢。',
            "ex2_h2": '先设 `best = None`。一个 task 如果 Ready，并且（`best is None` 或者它的 prio 更大），就胜过 `best`。最后如果 `best` 还是 `None`，返回 `"idle"`。',
            "ex2_a": """```python
best = None
for task in tasks:
    if task["ready"] and (best is None or task["prio"] > best["prio"]):
        best = task
return "idle" if best is None else best["name"]
```""",
            "sim_head": '你的调度器重放第 5 步（控制：每 20 ms 做 3 ms；通信：t = 5 ms 起一个 30 ms 的活）。一个字符 = 1 ms：█ 控制，▒ 通信，· idle。',
            "sim_hi": '控制优先级 3，通信 2：控制最大 jitter **{j:.1f} ms**。',
            "sim_lo": '控制优先级 1，通信 2：控制最大 jitter **{j:.1f} ms**。',
            "sim_key": '同样的 task、同样的工作，只改了优先级。这就是我们固件里控制 task 优先级最高的原因。',
            "ex3_md": """## ✏️ 3 · 第 3 层：输出限幅

**`clamp_frame(prev, target, limits, max_step)`** 是写舵机前的最后一道检查。对 18 个关节中的每一个 `j`：

1. 如果有上一帧，把变化限制在 ±`max_step` 以内：值必须在 `prev[j] − max_step` 和 `prev[j] + max_step` 之间；
2. 然后把它限制在这个关节自己的范围 `limits[j % 3]` 里（它所在腿的第 1、2 或 3 个关节）。

填好 `out`。最后的计数已经写好了：值被改动过的关节算一次限幅。""",
            "ex3_h1": '`min(max(v, lo), hi)` 把 v 限制在 [lo, hi] 里。用两次：一次用 `prev[j]` 附近的步长窗口，一次用关节范围。',
            "ex3_h2": '顺序有一点讲究：范围放在**最后**，这样发给舵机的角度一定在范围内，即使上一帧不在。',
            "ex3_a": """```python
for j in range(18):
    lo, hi = limits[j % 3]
    v = target[j]
    if prev is not None:
        v = min(max(v, prev[j] - max_step), prev[j] + max_step)
    out[j] = min(max(v, lo), hi)
```""",
            "ex3_cols": '检查器显示 R1 腿的三个角、R2 腿的三个角，以及限幅次数。',
            "ex3_after": '在固件里，这个计数不会被丢掉：它会累加起来，每 10 s 和其他统计一起发回电脑。限幅计数不是 0，说明上面某个地方有 bug，尽管机器人一直在安全地运动。',
            "ex4_md": """## ✏️ 4 · 第 1、2 层：安全状态机

**`next_state(state, event)`** 实现页面第 8 步的图：

| 从 | 事件 | 到 |
|---|---|---|
| RELAXED | `"A"` | STANDUP |
| STANDUP | `"standup_done"` | RUN |
| RUN | `"ik_fail"` | HOLD |
| HOLD | `"A"` | HOMING |
| HOMING | `"home_done"` | RUN |

其他任何组合都保持状态不变。（超时不改变状态：第 1 层通过下面的指令起作用。）

**`command_for(now_ms, last_rx_ms, cmd)`** 是第 1 层：最新指令 `cmd` 不超过 `TIMEOUT_MS` = 300 ms 时返回它，否则返回 `(0, 0, 0)`。""",
            "ex4_h1": '用一个 dict，键是 `(state, event)` 对，值是新状态。表里没有这对时，`moves.get(key, state)` 返回原状态。',
            "ex4_h2": '“超过 300 ms”就是 `now_ms - last_rx_ms > TIMEOUT_MS`。正好 300 ms 仍然算新的。',
            "ex4_a": """```python
moves = {("RELAXED", "A"): "STANDUP", ("STANDUP", "standup_done"): "RUN", ("RUN", "ik_fail"): "HOLD",
         ("HOLD", "A"): "HOMING", ("HOMING", "home_done"): "RUN"}
return moves.get((state, event), state)

# command_for
if now_ms - last_rx_ms > TIMEOUT_MS:
    return (0.0, 0.0, 0.0)
return tuple(cmd)
```""",
            "rule_check": '规则 1 检查通过：没有任何自动事件（timeout、ik_fail、home_done、standup_done）会让静止的机器人（RELAXED 或 HOLD）切到别的状态。',
            "r1_md": """## ★ 奖励 · 拔线

仿真机器人以 40 mm/s 向前走。电脑每秒发 25 条指令，链路会丢一些包。到你选的时刻，线被拔掉。每一帧都经过**你的** `command_for`、`next_state` 和 `clamp_frame`（每帧 3°，关节范围）。拖动可以转视角。""",
            "r_loss": '丢包率（%）',
            "r_unplug": '拔线时刻（s）',
            "r1_done": '线在 **{u:.1f} s** 被拔掉。你的第 1 层在 **{d:.2f} s** 后发现，把指令换成零；Walker 减速，让每条摆动中的腿落回 home 位置，机器人在 **{s:.2f} s** 站定。限幅次数：**{c}**。拔线前丢了 {n} 个包，没有一次让它停下。',
            "r1_false": '机器人在 {s:.2f} s 就停了，**早于**拔线：连续丢了好几个包，看起来像断线（共丢 {n} 个）。降低丢包率，或者想想更长的超时会带来什么代价。',
            "r1_never": '机器人一直没停。检查 `command_for` 在最后一条指令过旧时是否返回 (0, 0, 0)。',
            "robot_md": """## 🤖 附加 · 在真机器人上

阶段 7 固件在 `code/firmware/hexapod/`。机器人**架空**（垫在盒子上，脚离开桌面）：

1. 先保存能用的传话固件，随时可以烧回去。
2. 烧录 `hexapod.ino`（Arduino IDE，开发板选 “ESP32 Dev Module”），然后运行 `python3 esp_teleop.py`，按 A：舵机逐个上电，机器人站起来。
3. 用摇杆走起来，然后拔掉 USB 线。录下来：大约半秒内机器人应该开始收脚（不再往前迈步），几秒内所有腿都落地静止。
4. 固件每 10 s 打印一行统计：帧数、超时次数、最慢一帧耗时、限幅、IK 失败、坏行。我们的结果：0 次超时，最慢 ≈ 4.1 ms。""",
            "outro": """## 你刚学到的
- **用闹钟，不用 delay：**每帧计划在 k × 20 ms，误差永远不会累积；比较时间用有符号差值，71.6 分钟的溢出就骗不了你。
- **调度器的规则：**Ready 的 task 里优先级最高的运行。给控制最高优先级并让它睡觉等待，它的时序就不再受任何其他东西影响。
- **分层安全保护**，每层只做一件事：超时 → 站稳，IK 失败 → 冻结，限幅 → 计数，看门狗 → 重启。自动发生的变化永远只往安全方向走。

**下一步：阶段 8 · 感知自己的身体。**机器人已经能自己思考了。接下来它要学会感觉：哪边是下，转了多少，腿什么时候碰到了东西。""",
        },
    }
    return (TEXT,)


if __name__ == "__main__":
    app.run()
