import marimo

__generated_with = "0.25.2"
app = marimo.App(width="medium", app_title="HexPod Academy · Stage 8 Sensing the body")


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
    _names = ["tilt", "gyro", "filter", "contact"]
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
    # ── Given (Stages 1 and 3) — you don't need to change anything here ──
    L1, L2, L3 = 62.0, 76.0, 132.0
    LIMITS = [(-45, 45), (-75, 75), (15, 165)]
    LEGS = ["R1", "R2", "R3", "L1", "L2", "L3"]
    MOUNTS = [(85.2, -49.2, -30), (0, -98.4, -90), (-85.2, -49.2, -150),     # (mx, my, alpha) per leg:
              (85.2, 49.2, 30), (0, 98.4, 90), (-85.2, 49.2, 150)]          # coxa position (mm), leg direction (deg)
    FEET = np.array([[mx + 162 * np.cos(np.radians(a)), my + 162 * np.sin(np.radians(a)), -89.5]
                     for mx, my, a in MOUNTS])                               # planted feet, world frame (mm)

    def fk(theta1, theta2, theta3):
        t1, t2, t23 = np.radians(theta1), np.radians(theta2), np.radians(theta2 - theta3)
        r = L1 + L2 * np.cos(t2) + L3 * np.cos(t23)
        return np.array([r * np.cos(t1), r * np.sin(t1), L2 * np.sin(t2) + L3 * np.sin(t23)])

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

    def rot(roll, pitch, yaw):
        """Body orientation (degrees) -> 3×3 rotation matrix R = Rz(yaw) · Ry(pitch) · Rx(roll)."""
        r, p, y = np.radians([roll, pitch, yaw])
        Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
        Ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
        Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
        return Rz @ Ry @ Rx

    def to_leg_frame(f, pose, i):
        """World foot f, body pose (x, y, z, roll, pitch, yaw) -> the same foot in leg i's frame."""
        R = rot(*pose[3:])
        pb = R.T @ (np.asarray(f, dtype=float) - np.asarray(pose[:3], dtype=float))   # world -> body
        mx, my, a = MOUNTS[i]
        d = pb - np.array([mx, my, 0])                                               # body -> coxa
        c, s = np.cos(np.radians(a)), np.sin(np.radians(a))
        return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], d[2]])           # Rz(-alpha)

    def body_ik(pose):
        """Body pose -> (18 joint angles as one array, None), or (None, name of the first leg that can't reach)."""
        out = []
        for i in range(6):
            a = ik(*to_leg_frame(FEET[i], pose, i))
            if a is None:
                return None, LEGS[i]
            out.extend(a)
        return np.array(out), None
    return FEET, body_ik, rot


@app.cell(hide_code=True)
def _(mo, t):
    mo.vstack([mo.md(t("ex1_md")), mo.accordion({t("hint") + " 1": mo.md(t("ex1_h1")), t("hint") + " 2": mo.md(t("ex1_h2")), t("answer"): mo.md(t("ex1_a"))})])
    return


@app.cell
def _(np):
    def tilt_from_accel(fx, fy, fz):
        """Accelerometer reading (m/s², x forward, y left, z up) -> (roll, pitch) in degrees.
        Positive pitch = nose down, positive roll = left side up (the Stage 5 angles)."""
        roll = np.degrees(np.arctan2(fy, fz))
        pitch = np.degrees(np.arctan2(-fx, np.hypot(fy, fz)))
        return roll, pitch
    return (tilt_from_accel,)


@app.cell(hide_code=True)
def _(check, mo, np, rot, t, tilt_from_accel):
    def _f(roll, pitch):
        return tuple(float(v) for v in rot(roll, pitch, 0).T @ np.array([0, 0, 9.81]))
    ok1, _v = check(tilt_from_accel, [((0, 0, 9.81), (0, 0), "flat"),
                                      ((-1.7035, 0, 9.661), (0, 10), "page example: nose down 10°"),
                                      (_f(20, 0), (20, 0), "roll 20°"),
                                      (_f(-5, 8), (-5, 8), "roll −5°, pitch 8°"),
                                      ((0, 0, -9.81), (180, 0), "upside down"),
                                      ((0, 0, 4.9), (0, 0), "falling (half gravity): still 0")], tol=0.05, radians_hint=True)
    mo.vstack([_v, mo.md(t("ex1_after")) if ok1 else mo.md("")])
    return (ok1,)


@app.cell(hide_code=True)
def _(mo, t):
    mo.vstack([mo.md(t("ex2_md")), mo.accordion({t("hint") + " 1": mo.md(t("ex2_h1")), t("hint") + " 2": mo.md(t("ex2_h2")), t("answer"): mo.md(t("ex2_a"))})])
    return


@app.cell
def _(np):
    MIN_STILL = 50       # readings: 1 s at 50 Hz
    MAX_SPREAD = 0.3     # °/s: a larger standard deviation means the robot was not really still

    def estimate_bias(samples):
        """Gyro readings (°/s) taken while the robot should be still -> their mean,
        or None if there are fewer than MIN_STILL of them or their standard deviation is above MAX_SPREAD."""
        s = np.asarray(samples, dtype=float)
        if len(s) < MIN_STILL or np.std(s) > MAX_SPREAD:
            return None
        return float(np.mean(s))

    def integrate_gyro(rates, dt, bias):
        """Rates ω_k (°/s), one per frame -> headings ψ_k (°) after each frame, starting from ψ = 0:
        ψ_k = ψ_(k-1) + (ω_k − bias) · dt. Returns a list as long as rates."""
        psi, out = 0.0, []
        for w in rates:
            psi += (w - bias) * dt
            out.append(psi)
        return out
    return estimate_bias, integrate_gyro


@app.cell(hide_code=True)
def _(check, estimate_bias, integrate_gyro, mo, np, t, verdict):
    _rng = np.random.default_rng(4)
    _still = 0.69 + 0.09 * _rng.standard_normal(100)
    _moved = _still.copy(); _moved[40:60] += 2.0
    _okB, _vB = check(estimate_bias, [((_still,), float(np.mean(_still)), "100 still readings"),
                                      ((_still[:49],), None, "only 49 readings"),
                                      ((_moved,), None, "someone picked it up"),
                                      (([0.5] * 50,), 0.5, "exactly 50, all 0.5")], tol=1e-6)
    _okI, _vI = check(lambda r, d, b: None if integrate_gyro(r, d, b) is None else [round(float(x), 6) for x in integrate_gyro(r, d, b)],
                      [(([10, 10, 10], 0.5, 0), [5, 10, 15], "10 °/s for 1.5 s"),
                       (([1, 1, 1, 1], 1, 1), [0, 0, 0, 0], "pure bias: no turning"),
                       (([0.69] * 3, 0.02, 0), [0.0138, 0.0276, 0.0414], "uncorrected bias")], tol=1e-6)
    ok2 = _okB and _okI
    _extra = mo.md("")
    if ok2:
        # five minutes of the page's Step 3: still 10 s, turn 90° in 15 s, walk 50 s, four times; bias warms up
        _dt, _n = 0.02, 15000
        _ts = np.arange(_n) * _dt
        _ph = _ts % 75
        _true = np.where((_ph >= 10) & (_ph < 25), 6.0, 0.0)
        _w = _true + 0.69 + 0.005 * _ts / 60 + 0.09 * np.random.default_rng(7).standard_normal(_n)
        _b0 = estimate_bias(_w[:500])
        _once = integrate_gyro(_w, _dt, _b0)[-1] - 360
        _psi, _b = 0.0, _b0
        for _s in range(4):
            _k0 = _s * 3750
            _b = estimate_bias(_w[_k0:_k0 + 500]) or _b
            _psi = _psi + integrate_gyro(_w[_k0:_k0 + 3750], _dt, _b)[-1]
        _raw = integrate_gyro(_w, _dt, 0.0)[-1] - 360
        _extra = verdict(True, [t("ex2_after").format(raw=_raw, once=_once, zupt=_psi - 360)])
    mo.vstack([mo.md("`estimate_bias`"), _vB, mo.md("`integrate_gyro`"), _vI, _extra])
    return (ok2,)


@app.cell(hide_code=True)
def _(mo, t):
    mo.vstack([mo.md(t("ex3_md")), mo.accordion({t("hint") + " 1": mo.md(t("ex3_h1")), t("hint") + " 2": mo.md(t("ex3_h2")), t("answer"): mo.md(t("ex3_a"))})])
    return


@app.cell
def _():
    def complementary(rates, acc_angles, dt, alpha):
        """rates: gyro rate about the tilt axis (°/s), acc_angles: tilt from the accelerometer (°), one of each per frame.
        Returns the filtered tilt after every frame. Frame 0 starts from the accelerometer: est_0 = acc_angles[0];
        then est_k = alpha · (est_(k-1) + rates[k] · dt) + (1 − alpha) · acc_angles[k]."""
        est = [float(acc_angles[0])]
        for k in range(1, len(rates)):
            est.append(alpha * (est[-1] + rates[k] * dt) + (1 - alpha) * acc_angles[k])
        return est
    return (complementary,)


@app.cell(hide_code=True)
def _(check, complementary, mo, np, t, verdict):
    _okS, _vS = check(lambda *a: None if complementary(*a) is None else [round(float(x), 6) for x in complementary(*a)],
                      [(([0, 0, 0], [5, 5, 5], 0.02, 0.0), [5, 5, 5], "α = 0: accelerometer only"),
                       (([0, 50, 50], [0, 0, 0], 0.02, 1.0), [0, 1, 2], "α = 1: gyro only"),
                       (([0, 0, 0], [0, 10, 10], 0.02, 0.9), [0, 1, 1.9], "α = 0.9, a step in the accelerometer")], tol=1e-6)
    ok3, _extra = False, mo.md("")
    if _okS:
        # 12 s of the page's Step 4: walk onto an 8° board at t = 4 s, shaking accelerometer, biased gyro
        _dt, _n = 0.02, 600
        _ts = np.arange(_n) * _dt
        _true = 8 * np.clip(_ts - 4, 0, 1)
        _r = np.random.default_rng(3)
        _shake = 0.6 * (np.sin(2 * np.pi * 1.6 * _ts) + 0.5 * np.sin(2 * np.pi * 4.1 * _ts + 1) + 0.3 * _r.standard_normal(_n))
        _acc = _true + np.degrees(np.arctan(_shake / 9.81))
        _rate = np.gradient(_true, _dt) + 0.5 + 0.09 * _r.standard_normal(_n)
        _rms = lambda a: float(np.sqrt(np.mean((np.asarray(a) - _true) ** 2)))
        _e_acc, _e_gyro = _rms(_acc), _rms(complementary(_rate, _acc, _dt, 1.0))
        _rows = [f"| {a} | {_rms(complementary(_rate, _acc, _dt, a)):.2f}° |" for a in (0.5, 0.9, 0.98, 0.995)]
        _e98 = _rms(complementary(_rate, _acc, _dt, 0.98))
        ok3 = _e98 < min(_e_acc, _e_gyro)
        _extra = verdict(ok3, [t("ex3_after").format(acc=_e_acc, gyro=_e_gyro),
                               "| α | RMS error |\n|---|---|\n" + "\n".join(_rows)])
    mo.vstack([_vS, _extra])
    return (ok3,)


@app.cell(hide_code=True)
def _(mo, t):
    mo.vstack([mo.md(t("ex4_md")), mo.accordion({t("hint") + " 1": mo.md(t("ex4_h1")), t("hint") + " 2": mo.md(t("ex4_h2")), t("answer"): mo.md(t("ex4_a"))})])
    return


@app.cell
def _(np):
    def detect_contact(current, n_base, thresh, confirm):
        """current: total servo current (mA), one value per frame, while one leg reaches out.
        The first n_base frames set the baseline (their mean). Contact = the current is more than thresh above
        the baseline for confirm frames in a row. Returns the frame index where that run reaches confirm, or None."""
        base = float(np.mean(current[:n_base]))
        run = 0
        for k in range(n_base, len(current)):
            run = run + 1 if current[k] > base + thresh else 0
            if run >= confirm:
                return k
        return None
    return (detect_contact,)


@app.cell(hide_code=True)
def _(check, detect_contact, mo, np, t, verdict):
    _flat = [1000.0] * 10 + [1000, 1200, 1000, 1200, 1200, 1200, 1300]
    _okD, _vD = check(detect_contact, [((_flat, 10, 100, 1), 11, "one frame is enough"),
                                       ((_flat, 10, 100, 3), 15, "three in a row (the blip at 11 does not count)"),
                                       ((_flat, 10, 250, 2), None, "threshold too high: never"),
                                       (([0, 0, 0, 0, 900, 900], 2, 100, 2), 5, "short baseline")], tol=0)
    ok4, _extra = _okD, mo.md("")
    if _okD:
        def _probe(seed, walking):
            r = np.random.default_rng(seed)
            touch, ph, k = int(r.integers(70, 110)), r.uniform(0, 6.28), np.arange(150)
            i = 1200 + (300 * np.sin(2 * np.pi * 1.2 * k * 0.02 + ph) + 40 * r.standard_normal(150) if walking else 15 * r.standard_normal(150))
            return i + 15 * np.clip(k - touch, 0, None), touch
        _lines = []
        for _walking in (False, True):
            _fa = _miss = 0; _late = []
            for _s in range(100):
                _i, _tc = _probe(_s, _walking)
                _d = detect_contact(_i, 10, 120, 3)
                if _d is None: _miss += 1
                elif _d < _tc: _fa += 1
                else: _late.append((_d - _tc) * 20)
            _lines.append(t("ex4_row").format(m=t("walking") if _walking else t("standing"), fa=_fa, miss=_miss,
                                              late=np.mean(_late) if _late else float("nan")))
        _extra = verdict(True, [t("ex4_after")] + _lines)
    mo.vstack([_vD, _extra])
    return (ok4,)


@app.cell(hide_code=True)
def _(mo, t):
    b_pitch = mo.ui.slider(-10, 10, value=8, step=1, label=t("r_pitch"), show_value=True)
    b_roll = mo.ui.slider(-10, 10, value=5, step=1, label=t("r_roll"), show_value=True)
    gain = mo.ui.slider(0.02, 0.5, value=0.08, step=0.02, label=t("r_gain"), show_value=True)
    mo.vstack([mo.md(t("r1_md")), mo.hstack([b_pitch, b_roll, gain], wrap=True)])
    return b_pitch, b_roll, gain


@app.cell(hide_code=True)
def _(b_pitch, b_roll, body_ik, complementary, estimate_bias, gain, mo, np, ok1, ok2, ok3, ok4, player, rot, t, tilt_from_accel):
    def _tilt_of(R):
        """Exact roll and pitch of a rotation, read the way an accelerometer would."""
        f = R.T @ np.array([0.0, 0.0, 9.81])
        return np.degrees(np.arctan2(f[1], f[2])), np.degrees(np.arctan2(-f[0], np.hypot(f[1], f[2])))

    def _level(board_roll, board_pitch, K, dt=0.02, T=6.0, delay=2):
        rng = np.random.default_rng(2)
        n = int(T / dt)
        cmd = np.zeros(2)                                   # commanded body roll, pitch (relative to the board)
        g_roll, g_pitch, a_roll, a_pitch, worlds, frames, poses, labels = [], [], [], [], [], [], [], []
        bias = None
        prev_world = np.zeros(2)
        for k in range(n):
            s = k * dt
            ramp = float(np.clip((s - 1.0) / 0.5, 0, 1))      # the board tilts between 1.0 and 1.5 s
            Rw = rot(board_roll * ramp, board_pitch * ramp, 0) @ rot(cmd[0], cmd[1], 0)
            world = np.array(_tilt_of(Rw))
            worlds.append(world)
            seen = worlds[max(0, k - delay)]               # servos and bus: the IMU sees the body 2 frames late
            shake = 0.15 * rng.standard_normal(3)
            f = rot(*seen, 0).T @ np.array([0.0, 0.0, 9.81]) + shake
            ar, ap = tilt_from_accel(*f)
            a_roll.append(float(ar)); a_pitch.append(float(ap))
            rate = (seen - (worlds[max(0, k - delay - 1)] if k > delay else seen)) / dt
            g_roll.append(float(rate[0] + 0.4 + 0.09 * rng.standard_normal()))
            g_pitch.append(float(rate[1] - 0.3 + 0.09 * rng.standard_normal()))
            if k == 49:                                     # one second standing still on the floor: learn the bias
                bias = (estimate_bias(g_roll[:50]) or 0.0, estimate_bias(g_pitch[:50]) or 0.0)
            if bias is not None and k >= 50:
                est_r = complementary(np.array(g_roll[50:]) - bias[0], a_roll[50:], dt, 0.98)[-1]
                est_p = complementary(np.array(g_pitch[50:]) - bias[1], a_pitch[50:], dt, 0.98)[-1]
                cmd = np.clip(cmd - K * np.array([est_r, est_p]), -15, 15)
            pose = [0, 0, 0, float(cmd[0]), float(cmd[1]), 0]
            ang, bad = body_ik(pose)
            if ang is None:
                return None, bad
            frames.append([[round(float(v), 2) for v in ang[3 * i: 3 * i + 3]] for i in range(6)])
            poses.append([round(v, 2) for v in pose])
            labels.append(f"t = {s:4.2f} s   board ({board_roll * ramp:+.1f}°, {board_pitch * ramp:+.1f}°)   "
                          f"body in world: roll {world[0]:+5.1f}°  pitch {world[1]:+5.1f}°")
        return (frames, poses, labels, np.array(worlds)), None

    if not (ok1 and ok2 and ok3 and ok4):
        _out = mo.callout(mo.md("🔒 " + t("r_locked")), kind="neutral")
    else:
        _res, _bad = _level(b_roll.value, b_pitch.value, gain.value)
        if _res is None:
            _out = mo.callout(mo.md(t("r1_reach").format(leg=_bad)), kind="danger")
        else:
            _f, _p, _l, _w = _res
            _tilt = np.hypot(_w[:, 0], _w[:, 1])
            _outside = np.nonzero(_tilt > 1.0)[0]
            _settle = (_outside[-1] + 1) * 0.02 - 1.0 if len(_outside) and _outside[-1] < len(_tilt) - 1 else None
            _cfg = {"mode": "hex", "fps": 25, "angles": _f[::2], "poses": _p[::2], "labels": _l[::2]}
            _msg = (t("r1_done").format(b=np.hypot(b_roll.value, b_pitch.value), e=_tilt[-1], s=_settle, mx=_tilt.max())
                    if _settle is not None else t("r1_wobble").format(e=_tilt[-1]))
            _out = mo.vstack([player(_cfg, 420), mo.callout(mo.md(_msg), kind="success" if _settle is not None else "warn")])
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
            "crumb": 'Stage 8 · Sensing the body · practice',
            "intro": """# Which way is down?

This notebook goes with the [Stage 8 page](../index.html). You will turn raw sensor numbers into answers, one small function at a time: tilt from gravity, heading from a drifting gyro, a filter that blends the two, and a detector that feels a leg touch a wall.

Edit the cells marked ✏️; the checker under each one turns green when your code is right. Hints open one at a time.""",
            "given_md": """## Given: Stage 5’s body IK

The cell below is Stage 5’s reference code: `rot(roll, pitch, yaw)`, `ik`, and `body_ik(pose)`, which turns a body pose into 18 joint angles while all six feet stay planted. You do not need to change it. The reward uses it to tilt the body against a sloping board.""",
            "ex1_md": """## ✏️ 1 · Tilt from gravity

**`tilt_from_accel(fx, fy, fz)`** gets one accelerometer reading in m/s² (sensor axes: x forward, y left, z up when the body is level) and returns **(roll, pitch) in degrees**:

roll φ = atan2(f<sub>y</sub>, f<sub>z</sub>) pitch θ = atan2(−f<sub>x</sub>, √(f<sub>y</sub>² + f<sub>z</sub>²))

Positive pitch is nose down and positive roll is left side up, the same angles as Stage 5.""",
            "ex1_h1": '`np.arctan2(y, x)` returns radians; wrap it in `np.degrees(...)`. Note the order: **y first**.',
            "ex1_h2": '√(f<sub>y</sub>² + f<sub>z</sub>²) is `np.hypot(fy, fz)`.',
            "ex1_a": """```python
roll = np.degrees(np.arctan2(fy, fz))
pitch = np.degrees(np.arctan2(-fx, np.hypot(fy, fz)))
return roll, pitch
```""",
            "ex1_after": 'Look at the last row: in free fall at half gravity the angles are still 0. `atan2` only uses the **direction** of f, not its size. That is good for tilt, but it also means the accelerometer cannot tell “tilted” from “accelerating sideways”: both turn the arrow.',
            "ex2_md": """## ✏️ 2 · Heading from a gyro

**`estimate_bias(samples)`** gets the gyro readings (°/s) from a moment when the robot should be standing still. Return their mean, which is the bias b. But refuse (return `None`) when there are fewer than `MIN_STILL` = 50 readings, or when their standard deviation is above `MAX_SPREAD` = 0.3 °/s: someone was moving the robot.

**`integrate_gyro(rates, dt, bias)`** adds up the turning: ψ<sub>k</sub> = ψ<sub>k−1</sub> + (ω<sub>k</sub> − b) · Δt, starting from ψ = 0, and returns the heading after **every** frame.""",
            "ex2_h1": '`np.mean(s)` and `np.std(s)` do the statistics. Turn the input into an array first: `s = np.asarray(samples, dtype=float)`.',
            "ex2_h2": 'For the integral keep a running total `psi` and append it after each step. The first value in the list is already after one frame.',
            "ex2_a": """```python
s = np.asarray(samples, dtype=float)
if len(s) < MIN_STILL or np.std(s) > MAX_SPREAD:
    return None
return float(np.mean(s))

# integrate_gyro
psi, out = 0.0, []
for w in rates:
    psi += (w - bias) * dt
    out.append(psi)
return out
```""",
            "ex2_after": 'Your two functions on five simulated minutes (the page’s Step 3: four 90° turns, the bias warming up by 0.005 °/s per minute). Heading error at the end: no correction **{raw:.1f}°**, bias measured once **{once:.1f}°**, re-measured at every stop **{zupt:.1f}°**.',
            "ex3_md": """## ✏️ 3 · The complementary filter

**`complementary(rates, acc_angles, dt, alpha)`** blends the gyro and the accelerometer, frame by frame. Start from the accelerometer, then:

est<sub>k</sub> = α · (est<sub>k−1</sub> + ω<sub>k</sub> · Δt) + (1 − α) · θ<sub>acc,k</sub>

Return the whole list of estimates. The checker then runs it on 12 s of noisy simulated walking, the same as the page’s Step 4.""",
            "ex3_h1": 'Start the list with `float(acc_angles[0])`, then loop `for k in range(1, len(rates))` and append one new estimate each time, using `est[-1]` for the previous one.',
            "ex3_h2": 'Check the two extremes by hand: α = 0 must return the accelerometer angles unchanged, α = 1 must be a pure gyro integral.',
            "ex3_a": """```python
est = [float(acc_angles[0])]
for k in range(1, len(rates)):
    est.append(alpha * (est[-1] + rates[k] * dt) + (1 - alpha) * acc_angles[k])
return est
```""",
            "ex3_after": 'Error over the 12 s (RMS against the true tilt): accelerometer alone **{acc:.2f}°**, gyro alone **{gyro:.2f}°**. Your filter for a few α:',
            "ex4_md": """## ✏️ 4 · Feeling a touch

**`detect_contact(current, n_base, thresh, confirm)`**: while one leg reaches towards a wall, `current` holds the total servo current (mA), one value per frame.

1. The first `n_base` frames are free air: their mean is the **baseline**.
2. From frame `n_base` on, count how many frames **in a row** have current > baseline + `thresh`.
3. Return the index of the frame where that count reaches `confirm`. If it never does, return `None`.""",
            "ex4_h1": 'Keep a counter `run`: add 1 when the frame is above the line, reset it to 0 when it is not.',
            "ex4_h2": 'Return `k` inside the loop, the moment `run >= confirm`. After the loop, `return None`.',
            "ex4_a": """```python
base = float(np.mean(current[:n_base]))
run = 0
for k in range(n_base, len(current)):
    run = run + 1 if current[k] > base + thresh else 0
    if run >= confirm:
        return k
return None
```""",
            "ex4_after": 'Your detector on 100 simulated probes each way (threshold 120 mA, 3 frames, baseline 10 frames; the current rises 15 mA per frame after the touch):',
            "ex4_row": '**{m}:** {fa} false alarms, {miss} missed; when right, it noticed {late:.0f} ms after the touch.',
            "standing": 'probing while standing still',
            "walking": 'probing while walking',
            "r1_md": """## ★ Reward · Level yourself

The simulated robot stands on a board. After one second standing still (your `estimate_bias` learns the gyro bias), the board tilts. Every frame: a noisy accelerometer and a biased gyro → **your** `tilt_from_accel` and `complementary` (α = 0.98) → the commanded body tilt changes by −K × the estimate → Stage 5’s `body_ik` with all six feet planted. The measurement arrives two frames late.

In the view the grid is **the board**, so when the robot has levelled itself the body leans against the grid by the board’s tilt. Drag to turn the view.""",
            "r_pitch": 'board pitch (°)',
            "r_roll": 'board roll (°)',
            "r_gain": 'gain K',
            "r1_done": 'The board tilted **{b:.1f}°**. The body’s tilt in the world peaked at {mx:.1f}° and was back within 1° **{s:.2f} s** after the board started moving. Final tilt: **{e:.2f}°**. Try a large K to see the delay make it wobble.',
            "r1_wobble": 'The body never settled within 1° of level (final tilt {e:.1f}°). The gain is too large for the two-frame delay: lower K.',
            "r1_reach": 'Leg {leg} cannot reach its foot for that pose. Use a smaller board tilt.',
            "robot_md": """## 🤖 Bonus · On the real robot

The sensor test sketch (`sensor_test.ino`, from our Stage 8 sensor build) prints one line per reading: current, bus voltage, then gyro (°/s) and accelerometer (m/s²).

1. Lay the robot on its back on a book so it is tilted, and copy a few accelerometer lines.
2. Our IMU is mounted **upside down** (x forward, y right, z down). Turn it into this notebook’s axes first: `(ax, -ay, -az)`. Then call your `tilt_from_accel`.
3. Compare with a phone’s spirit-level app held on the body. Within a degree or two? Then the signs are right, and only then is it safe to close a loop.
4. With the robot standing still, copy 100 gyro z readings into `estimate_bias`. Ours read about 0.69 °/s.""",
            "outro": """## What you just learned
- **Tilt comes from gravity’s direction**, read with two `atan2`s. Any real acceleration bends that direction, so the accelerometer is noisy while walking.
- **Integrating a gyro turns a tiny bias into a growing error.** Measure the bias whenever the robot is still, and refuse a “still” period that was not.
- **A complementary filter** trusts the gyro for quick changes and the accelerometer for the long run; α sets where the hand-over happens.
- **Feedback:** measure, correct, measure again. The gain you can use is limited by how late the measurement arrives.
- **A cheap sensor can do a lot** if you choose when to read it: still, the total current shows a touch clearly.

**Next: Stage 9 · Where am I?** None of these sensors tells the robot where it is. Stage 9 builds the tool that combines guesses and measurements with the right weights: the Kalman filter.""",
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
            "crumb": '阶段 8 · 感知自己的身体 · 练习',
            "intro": """# 哪边是下？

这个 notebook 配合[阶段 8 页面](../index.html)。你会一次写一个小函数，把传感器的原始数字变成答案：从重力算倾角，从会漂移的陀螺仪算航向，把两者融合的滤波器，以及感觉到腿碰墙的检测器。

编辑标有 ✏️ 的格子；每个格子下面的检查器在你写对时变绿。提示一次打开一条。""",
            "given_md": """## 已给出：阶段 5 的机身 IK

下面这个格子是阶段 5 的参考代码：`rot(roll, pitch, yaw)`、`ik` 和 `body_ik(pose)`，它在六只脚都不动的情况下把机身位姿变成 18 个关节角。你不需要改它。奖励部分会用它让机身逆着斜板倾斜。""",
            "ex1_md": """## ✏️ 1 · 从重力算倾角

**`tilt_from_accel(fx, fy, fz)`** 拿到一次加速度计读数，单位 m/s²（传感器坐标轴：机身水平时 x 向前、y 向左、z 向上），返回**以度为单位的 (roll, pitch)**：

roll φ = atan2(f<sub>y</sub>, f<sub>z</sub>) pitch θ = atan2(−f<sub>x</sub>, √(f<sub>y</sub>² + f<sub>z</sub>²))

正的 pitch 是低头，正的 roll 是左边抬起，和阶段 5 的角相同。""",
            "ex1_h1": '`np.arctan2(y, x)` 返回弧度；外面套上 `np.degrees(...)`。注意顺序：**y 在前**。',
            "ex1_h2": '√(f<sub>y</sub>² + f<sub>z</sub>²) 就是 `np.hypot(fy, fz)`。',
            "ex1_a": """```python
roll = np.degrees(np.arctan2(fy, fz))
pitch = np.degrees(np.arctan2(-fx, np.hypot(fy, fz)))
return roll, pitch
```""",
            "ex1_after": '看最后一行：以一半重力下落时，角度仍然是 0。`atan2` 只用 f 的**方向**，不用它的大小。这对算倾角是好事，但也说明加速度计分不清“倾斜”和“侧向加速”：两者都会让箭头转向。',
            "ex2_md": """## ✏️ 2 · 从陀螺仪算航向

**`estimate_bias(samples)`** 拿到机器人本应静止时的陀螺仪读数（°/s）。返回它们的平均值，也就是零偏 b。但下面两种情况要拒绝（返回 `None`）：读数少于 `MIN_STILL` = 50 个；或者它们的标准差大于 `MAX_SPREAD` = 0.3 °/s（有人在动机器人）。

**`integrate_gyro(rates, dt, bias)`** 把转动累加起来：ψ<sub>k</sub> = ψ<sub>k−1</sub> + (ω<sub>k</sub> − b) · Δt，从 ψ = 0 开始，返回**每一帧**之后的航向。""",
            "ex2_h1": '统计用 `np.mean(s)` 和 `np.std(s)`。先把输入变成数组：`s = np.asarray(samples, dtype=float)`。',
            "ex2_h2": '积分时维护一个累计值 `psi`，每一步之后把它 append 进去。列表里第一个值已经是一帧之后的。',
            "ex2_a": """```python
s = np.asarray(samples, dtype=float)
if len(s) < MIN_STILL or np.std(s) > MAX_SPREAD:
    return None
return float(np.mean(s))

# integrate_gyro
psi, out = 0.0, []
for w in rates:
    psi += (w - bias) * dt
    out.append(psi)
return out
```""",
            "ex2_after": '你的两个函数跑五分钟仿真（页面第 3 步：四次 90° 转弯，零偏每分钟升温漂 0.005 °/s）。最后的航向误差：不修正 **{raw:.1f}°**，开头测一次零偏 **{once:.1f}°**，每次停下重测 **{zupt:.1f}°**。',
            "ex3_md": """## ✏️ 3 · 互补滤波

**`complementary(rates, acc_angles, dt, alpha)`** 一帧一帧地融合陀螺仪和加速度计。从加速度计开始，然后：

est<sub>k</sub> = α · (est<sub>k−1</sub> + ω<sub>k</sub> · Δt) + (1 − α) · θ<sub>acc,k</sub>

返回所有估计值组成的列表。检查器随后会在 12 s 的带噪声行走仿真上运行它，和页面第 4 步一样。""",
            "ex3_h1": '列表先放 `float(acc_angles[0])`，然后 `for k in range(1, len(rates))`，每次 append 一个新估计，上一个用 `est[-1]`。',
            "ex3_h2": '手算检查两个极端：α = 0 必须原样返回加速度计角度，α = 1 必须是纯陀螺仪积分。',
            "ex3_a": """```python
est = [float(acc_angles[0])]
for k in range(1, len(rates)):
    est.append(alpha * (est[-1] + rates[k] * dt) + (1 - alpha) * acc_angles[k])
return est
```""",
            "ex3_after": '12 s 内的误差（相对真实倾角的 RMS）：只用加速度计 **{acc:.2f}°**，只用陀螺仪 **{gyro:.2f}°**。你的滤波器在几个 α 下：',
            "ex4_md": """## ✏️ 4 · 感觉到碰触

**`detect_contact(current, n_base, thresh, confirm)`**：一条腿伸向墙的过程中，`current` 存的是舵机总电流（mA），每帧一个值。

1. 前 `n_base` 帧是在空中：它们的平均值是**基线**。
2. 从第 `n_base` 帧起，数有多少帧**连续**满足 电流 > 基线 + `thresh`。
3. 返回计数达到 `confirm` 的那一帧的下标。如果一直达不到，返回 `None`。""",
            "ex4_h1": '维护一个计数器 `run`：这一帧在线以上就加 1，不在就清零。',
            "ex4_h2": '在循环里，一旦 `run >= confirm` 就返回 `k`。循环结束后 `return None`。',
            "ex4_a": """```python
base = float(np.mean(current[:n_base]))
run = 0
for k in range(n_base, len(current)):
    run = run + 1 if current[k] > base + thresh else 0
    if run >= confirm:
        return k
return None
```""",
            "ex4_after": '你的检测器在两种情况下各跑 100 次仿真探测（阈值 120 mA，3 帧，基线 10 帧；碰到后电流每帧上升 15 mA）：',
            "ex4_row": '**{m}：**误报 {fa} 次，漏报 {miss} 次；判对时，平均在碰到后 {late:.0f} ms 发现。',
            "standing": '站着不动时探测',
            "walking": '边走边探测',
            "r1_md": """## ★ 奖励 · 自己找平

仿真机器人站在一块板上。先静止站一秒（你的 `estimate_bias` 学到陀螺仪零偏），然后板子倾斜。每一帧：带噪声的加速度计和带零偏的陀螺仪 → **你的** `tilt_from_accel` 和 `complementary`（α = 0.98）→ 机身指令倾角改变 −K × 估计值 → 阶段 5 的 `body_ik`，六只脚都不动。测量值晚两帧到达。

视图里网格就是**板子**，所以机器人找平之后，机身相对网格倾斜的角度正好等于板子的倾角。拖动可以转视角。""",
            "r_pitch": '板子 pitch（°）',
            "r_roll": '板子 roll（°）',
            "r_gain": '增益 K',
            "r1_done": '板子倾斜了 **{b:.1f}°**。机身在世界中的倾角最大到 {mx:.1f}°，在板子开始动之后 **{s:.2f} s** 回到 1° 以内。最终倾角：**{e:.2f}°**。试试很大的 K，看延迟怎样让它晃起来。',
            "r1_wobble": '机身一直没有稳定在水平 1° 以内（最终倾角 {e:.1f}°）。对两帧延迟来说增益太大了：减小 K。',
            "r1_reach": '{leg} 腿在这个位姿下够不到脚的位置。把板子倾角调小一些。',
            "robot_md": """## 🤖 附加 · 在真机器人上

传感器测试程序（`sensor_test.ino`，来自我们阶段 8 的传感器搭建）每次读数打印一行：电流、总线电压，然后是陀螺仪（°/s）和加速度计（m/s²）。

1. 把机器人放在一本书上让它倾斜，抄下几行加速度计读数。
2. 我们的 IMU 是**倒装**的（x 向前、y 向右、z 向下）。先换成本 notebook 的坐标轴：`(ax, -ay, -az)`，再调用你的 `tilt_from_accel`。
3. 拿手机的水平仪 app 贴在机身上对比。差一两度以内？那符号就是对的，只有这时闭环才安全。
4. 机器人静止时，抄 100 个陀螺仪 z 读数给 `estimate_bias`。我们的读数约 0.69 °/s。""",
            "outro": """## 你刚学到的
- **倾角来自重力的方向**，用两次 `atan2` 读出。任何真实加速度都会让这个方向偏转，所以走路时加速度计很吵。
- **积分陀螺仪会把很小的零偏变成越来越大的误差。**只要机器人静止就重测零偏，并拒绝其实不静止的“静止”时段。
- **互补滤波**在快速变化上信陀螺仪，在长期上信加速度计；α 决定交接发生在哪里。
- **反馈：**测量、修正、再测量。能用多大的增益，取决于测量来得有多晚。
- **便宜的传感器也能做很多事**，只要选对读它的时机：静止时，总电流能清楚地显示碰触。

**下一步：阶段 9 · 我在哪？**这些传感器没有一个能告诉机器人它在哪里。阶段 9 会做出一个工具，用正确的权重把猜测和测量结合起来：Kalman 滤波。""",
        },
    }
    return (TEXT,)


if __name__ == "__main__":
    app.run()
