import marimo

__generated_with = "0.25.2"
app = marimo.App(width="medium", app_title="HexPod Academy · Stage 9 Where am I? Estimation")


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
    _names = ["1D Kalman", "gate", "matrix update", "resample"]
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
    mo.vstack([mo.md(t("ex1_md")), mo.accordion({t("hint") + " 1": mo.md(t("ex1_h1")), t("hint") + " 2": mo.md(t("ex1_h2")), t("answer"): mo.md(t("ex1_a"))})])
    return


@app.cell
def _():
    def kf1_predict(mu, P, u, Q):
        """Belief N(mu, P) and a move u with noise variance Q -> (mu_bar, P_bar)."""
        return mu + u, P + Q

    def kf1_update(mu_bar, P_bar, z, R):
        """Prediction N(mu_bar, P_bar) and a reading z with noise variance R -> (mu, P, K)."""
        K = P_bar / (P_bar + R)
        return mu_bar + K * (z - mu_bar), (1 - K) * P_bar, K
    return kf1_predict, kf1_update


@app.cell(hide_code=True)
def _(check, kf1_predict, kf1_update, mo, t):
    _okP, _vP = check(kf1_predict, [((200, 25, 0, 400), (200, 425), "page example: walk 50 cm"),
                                    ((0, 4, 50, 1), (50, 5), "move 50, add 1")], tol=1e-9)
    _okU, _vU = check(kf1_update, [((200, 425, 212, 9), (211.7512, 8.8134, 0.97926), "page example: probe √R = 3"),
                                   ((100, 100, 110, 100), (105, 50, 0.5), "Predict question: two rulers"),
                                   ((0, 1, 10, 1e6), (0.00001, 1, 0.000001), "a useless sensor changes nothing")], tol=1e-3)
    ok1 = _okP and _okU
    mo.vstack([mo.md("`kf1_predict`"), _vP, mo.md("`kf1_update`"), _vU, mo.md(t("ex1_after")) if ok1 else mo.md("")])
    return (ok1,)


@app.cell(hide_code=True)
def _(mo, t):
    mo.vstack([mo.md(t("ex2_md")), mo.accordion({t("hint") + " 1": mo.md(t("ex2_h1")), t("answer"): mo.md(t("ex2_a"))})])
    return


@app.cell
def _(np):
    GATE = 2.7

    def gate(mu_bar, P_bar, z, R):
        """How surprising is z? Returns (score, accept): score = |z − mu_bar| / sqrt(P_bar + R),
        accept = score <= GATE."""
        score = abs(z - mu_bar) / np.sqrt(P_bar + R)
        return float(score), bool(score <= GATE)
    return (gate,)


@app.cell(hide_code=True)
def _(check, gate, mo, t):
    ok2, _v = check(gate, [((200, 425, 212, 9), (0.576, 1), "12 mm further: normal"),
                           ((200, 425, 280, 9), (3.840, 0), "80 mm further: the wall ended?"),
                           ((0, 16, -10, 9), (2.0, 1), "2σ: still accepted"),
                           ((0, 16, 14, 9), (2.8, 0), "2.8σ: rejected")], tol=1e-3)
    mo.vstack([_v, mo.md(t("ex2_after")) if ok2 else mo.md("")])
    return (ok2,)


@app.cell(hide_code=True)
def _(mo, t):
    mo.vstack([mo.md(t("ex3_md")), mo.accordion({t("hint") + " 1": mo.md(t("ex3_h1")), t("hint") + " 2": mo.md(t("ex3_h2")), t("answer"): mo.md(t("ex3_a"))})])
    return


@app.cell
def _(np):
    def kf_update(mu, Sigma, z, H, R):
        """Kalman update with matrices. mu: (n,), Sigma: (n, n), z: (m,), H: (m, n), R: (m, m).
        Returns (new mu, new Sigma)."""
        mu, Sigma = np.asarray(mu, dtype=float), np.asarray(Sigma, dtype=float)
        z, H, R = np.atleast_1d(np.asarray(z, dtype=float)), np.atleast_2d(np.asarray(H, dtype=float)), np.atleast_2d(np.asarray(R, dtype=float))
        S = H @ Sigma @ H.T + R
        K = Sigma @ H.T @ np.linalg.inv(S)
        mu_new = mu + K @ (z - H @ mu)
        Sigma_new = (np.eye(len(mu)) - K @ H) @ Sigma
        return mu_new, Sigma_new
    return (kf_update,)


@app.cell(hide_code=True)
def _(check, kf_update, mo, np, t):
    def _flat(*a):
        r = kf_update(*a)
        return None if r is None else np.concatenate([np.ravel(r[0]), np.ravel(r[1])])
    ok3, _v = check(_flat, [(([0, 0], [[100, 60], [60, 100]], [10], [[0, 1]], [[9]]),
                             [5.5046, 9.1743, 66.972, 4.954, 4.954, 8.2569], "page example: side probe, linked"),
                            (([0, 0], [[100, 0], [0, 100]], [10], [[0, 1]], [[9]]),
                             [0, 9.1743, 100, 0, 0, 8.2569], "not linked: x stays"),
                            (([5, 5], [[4, 0], [0, 4]], [7, 1], [[1, 0], [0, 1]], [[4, 0], [0, 4]]),
                             [6, 3, 2, 0, 0, 2], "two readings at once")], tol=1e-3)
    mo.vstack([mo.md(t("ex3_cols")), _v, mo.md(t("ex3_after")) if ok3 else mo.md("")])
    return (ok3,)


@app.cell(hide_code=True)
def _(mo, t):
    mo.vstack([mo.md(t("ex4_md")), mo.accordion({t("hint") + " 1": mo.md(t("ex4_h1")), t("hint") + " 2": mo.md(t("ex4_h2")), t("answer"): mo.md(t("ex4_a"))})])
    return


@app.cell
def _(np):
    def systematic_resample(weights, u0):
        """weights: N numbers adding up to 1. u0: one random number in [0, 1).
        Uses the N evenly spaced positions (u0 + m) / N, m = 0 … N−1, and returns, for each position,
        the index of the particle whose slice of the cumulative weights contains it."""
        N = len(weights)
        c = np.cumsum(weights)
        c[-1] = 1.0
        return [int(np.searchsorted(c, (u0 + m) / N, side="right")) for m in range(N)]
    return (systematic_resample,)


@app.cell(hide_code=True)
def _(check, mo, np, systematic_resample, t, verdict):
    _okR, _vR = check(lambda w, u: systematic_resample(w, u), [(([0.1, 0.2, 0.7], 0.5), [1, 2, 2], "three particles"),
                                                                (([0.25] * 4, 0.3), [0, 1, 2, 3], "equal weights: everyone once"),
                                                                (([0, 0, 1, 0], 0.9), [2, 2, 2, 2], "one particle has it all"),
                                                                (([0.5, 0, 0, 0.5], 0.0), [0, 0, 3, 3], "u0 = 0")], tol=0)
    ok4, _extra = _okR, mo.md("")
    if _okR:
        _w = np.random.default_rng(1).random(1000); _w /= _w.sum()
        _idx = systematic_resample(_w, 0.37)
        _cnt = np.bincount(_idx, minlength=1000)
        _err = float(np.max(np.abs(_cnt - 1000 * _w)))
        ok4 = _err < 1.0001
        _extra = verdict(ok4, [t("ex4_after").format(e=_err)])
    mo.vstack([_vR, _extra])
    return (ok4,)


@app.cell(hide_code=True)
def _(mo, t):
    every = mo.ui.slider(1, 6, value=2, step=1, label=t("r_every"), show_value=True)
    gyro = mo.ui.switch(value=True, label=t("r_gyro"))
    seed = mo.ui.slider(1, 20, value=3, step=1, label=t("r_seed"), show_value=True)
    mo.vstack([mo.md(t("r1_md")), mo.hstack([every, gyro, seed], wrap=True)])
    return every, gyro, seed


@app.cell(hide_code=True)
def _(every, gate, gyro, kf_update, mo, np, ok1, ok2, ok3, ok4, seed, systematic_resample, t):
    GAP = (1000, 1150)          # the side wall has an opening here
    FRONT, REACH, S_TRUE = 1500, 350, 1.08

    def _run(n_every, use_gyro, sd):
        rng = np.random.default_rng(sd)
        s_psi = np.radians(0.3 if use_gyro else 3.0)
        truth = np.array([0.0, 200.0, 0.0])
        dr = np.array([0.0, 200.0, 0.0])                           # dead reckoning: trusts every command
        mu = np.array([0.0, 200.0, 0.0, 1.0]); Sig = np.diag([25, 25, np.radians(1) ** 2, 0.05 ** 2])
        N = 400
        P = np.column_stack([5 * rng.standard_normal(N), 200 + 5 * rng.standard_normal(N),
                             np.radians(1) * rng.standard_normal(N), 1 + 0.05 * rng.standard_normal(N)])
        W = np.full(N, 1 / N)
        path_t, path_dr, path_kf, ells, rejected, probes = [truth[:2].copy()], [dr[:2].copy()], [mu[:2].copy()], [], 0, 0

        def move(dx, dy):
            nonlocal truth, dr, mu, Sig, P
            ln = np.hypot(dx, dy) / 100
            c, s = np.cos(truth[2]), np.sin(truth[2])
            bx, by = S_TRUE * dx + 2 * ln * rng.standard_normal(), S_TRUE * dy + (4 * rng.standard_normal() - 1) * ln
            truth[:2] += [bx * c - by * s, bx * s + by * c]
            veer = np.radians(2) * rng.standard_normal(); truth[2] += veer
            dpsi = veer + np.radians(0.3) * rng.standard_normal() if use_gyro else 0.0
            cd, sd_ = np.cos(dr[2]), np.sin(dr[2]); dr[:2] += [dx * cd - dy * sd_, dx * sd_ + dy * cd]; dr[2] += dpsi
            px, py, ps, sc = mu; cc, ss = np.cos(ps), np.sin(ps)
            wx, wy = dx * cc - dy * ss, dx * ss + dy * cc
            mu = np.array([px + sc * wx, py + sc * wy, ps + dpsi, sc])
            F = np.array([[1, 0, -sc * wy, wx], [0, 1, sc * wx, wy], [0, 0, 1, 0], [0, 0, 0, 1]])
            Rb = np.array([[cc, -ss], [ss, cc]]); Qp = Rb @ np.diag([(2 * ln) ** 2, (4 * ln) ** 2]) @ Rb.T
            Q = np.zeros((4, 4)); Q[:2, :2] = Qp; Q[2, 2] = s_psi ** 2; Q[3, 3] = 0.005 ** 2
            Sig = F @ Sig @ F.T + Q
            P[:, 3] += 0.005 * rng.standard_normal(N)
            ax = P[:, 3] * dx + 2 * ln * rng.standard_normal(N); ay = P[:, 3] * dy + 4 * ln * rng.standard_normal(N)
            P[:, 0] += ax * np.cos(P[:, 2]) - ay * np.sin(P[:, 2]); P[:, 1] += ax * np.sin(P[:, 2]) + ay * np.cos(P[:, 2])
            P[:, 2] += dpsi + s_psi * rng.standard_normal(N)

        def weigh(lik):
            nonlocal W, P
            W = W * lik; W = W / W.sum() if W.sum() > 0 else np.full(N, 1 / N)
            if 1 / np.sum(W ** 2) < N / 2:
                idx = systematic_resample(W, rng.random())
                P = P[np.asarray(idx)] + rng.standard_normal((N, 4)) * [1.5, 1.5, np.radians(0.1), 0.002]
                W = np.full(N, 1 / N)

        def side():
            nonlocal mu, Sig, rejected, probes
            probes += 1
            in_gap = GAP[0] <= truth[0] <= GAP[1]
            z = (REACH if in_gap else truth[1]) + 3 * rng.standard_normal()
            score, ok = gate(mu[1], Sig[1, 1], z, 9.0)
            if not ok:
                rejected += 1
                return
            mu, Sig = kf_update(mu, Sig, [z], [[0, 1, 0, 0]], [[9.0]])
            weigh(np.exp(-(z - P[:, 1]) ** 2 / 18))

        for k in range(1, 14):
            move(100, 0)
            if k == 6:                          # probe, step towards the wall, probe: makes the scale visible
                side(); move(0, -50)
            if k % n_every == 0 or k == 6:
                side()
            path_t.append(truth[:2].copy()); path_dr.append(dr[:2].copy()); path_kf.append(mu[:2].copy())
            ells.append((mu[:2].copy(), Sig[:2, :2].copy()))
        d = FRONT - truth[0]
        if d <= REACH:
            z = d + 3 * rng.standard_normal()
            mu, Sig = kf_update(mu, Sig, [z - FRONT], [[-1, 0, 0, 0]], [[9.0]])   # h = FRONT − px, written as H·x = z − FRONT
            weigh(np.exp(-(z - (FRONT - P[:, 0])) ** 2 / 18))
            path_kf.append(mu[:2].copy()); ells.append((mu[:2].copy(), Sig[:2, :2].copy())); path_t.append(truth[:2].copy())
        return dict(truth=truth, dr=dr, mu=mu, Sig=Sig, P=P, path_t=np.array(path_t), path_dr=np.array(path_dr),
                    path_kf=np.array(path_kf), ells=ells, rejected=rejected, probes=probes)

    def _svg(r):
        W_, H_, sc, x0, yb = 760, 330, 0.46, 20, 290
        X = lambda x: x0 + x * sc
        Y = lambda y: yb - y * sc
        out = [f"<svg viewBox='0 0 {W_} {H_}' style='width:100%;max-width:{W_}px;font:11px monospace;background:#fff;border-radius:8px'>"]
        out.append(f"<rect x='0' y='{yb}' width='{X(GAP[0])}' height='6' fill='#9aa5b1'/><rect x='{X(GAP[1])}' y='{yb}' width='{W_}' height='6' fill='#9aa5b1'/>")
        out.append(f"<rect x='{X(FRONT)}' y='0' width='6' height='{yb + 6}' fill='#9aa5b1'/>")
        for m in range(0, 1501, 250):
            out.append(f"<text x='{X(m)}' y='{yb + 22}' text-anchor='middle' fill='#5b6875'>{m}</text>")
        for p in r["P"][::2]:
            out.append(f"<circle cx='{X(p[0]):.1f}' cy='{Y(p[1]):.1f}' r='1.3' fill='#d9771f' opacity='.5'/>")
        for m, S in r["ells"]:
            w, v = np.linalg.eigh(S); a = np.degrees(np.arctan2(v[1, 1], v[0, 1]))
            out.append(f"<ellipse cx='{X(m[0]):.1f}' cy='{Y(m[1]):.1f}' rx='{2 * np.sqrt(max(w[1], 0)) * sc:.1f}' ry='{2 * np.sqrt(max(w[0], 0)) * sc:.1f}' "
                       f"transform='rotate({-a:.1f} {X(m[0]):.1f} {Y(m[1]):.1f})' fill='#2f6fb422' stroke='#2f6fb4' stroke-width='1'/>")
        line = lambda pts, col, dash: "<polyline fill='none' stroke='" + col + "' stroke-width='2' " + dash + " points='" + " ".join(f"{X(p[0]):.1f},{Y(p[1]):.1f}" for p in pts) + "'/>"
        out.append(line(r["path_dr"], "#c0392b", "stroke-dasharray='5 4'"))
        out.append(line(r["path_kf"], "#2f6fb4", ""))
        out.append(line(r["path_t"], "#16202a", ""))
        out.append("<text x='24' y='20' fill='#16202a'>— truth</text><text x='24' y='36' fill='#2f6fb4'>— your EKF (2σ)</text>"
                   "<text x='24' y='52' fill='#c0392b'>- - dead reckoning</text><text x='24' y='68' fill='#d9771f'>· particles</text>")
        out.append("</svg>")
        return "".join(out)

    if not (ok1 and ok2 and ok3 and ok4):
        _out = mo.callout(mo.md("🔒 " + t("r_locked")), kind="neutral")
    else:
        _r = _run(every.value, gyro.value, seed.value)
        _e_dr = float(np.hypot(*(_r["path_dr"][-1] - _r["truth"][:2])))
        _e_kf = float(np.hypot(*(_r["mu"][:2] - _r["truth"][:2])))
        _sx, _sy = np.sqrt(_r["Sig"][0, 0]), np.sqrt(_r["Sig"][1, 1])
        _inside = bool(abs(_r["mu"][0] - _r["truth"][0]) <= 2 * _sx and abs(_r["mu"][1] - _r["truth"][1]) <= 2 * _sy)
        _pf = _r["P"][:, :2].mean(axis=0)
        _msg = t("r1_done").format(dr=_e_dr, kf=_e_kf, sx=_sx, sy=_sy, s=_r["mu"][3], ss=np.sqrt(_r["Sig"][3, 3]),
                                   rej=_r["rejected"], n=_r["probes"], pf=float(np.hypot(*(_pf - _r["truth"][:2]))),
                                   honest=t("r1_honest") if _inside else t("r1_not_honest"))
        _out = mo.vstack([mo.Html(_svg(_r)), mo.callout(mo.md(_msg), kind="success")])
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
            "crumb": 'Stage 9 · Where am I? Estimation · practice',
            "intro": """# Where am I, and how sure am I?

This notebook goes with the [Stage 9 page](../index.html). You will build a Kalman filter from its smallest pieces, then let it track a simulated robot along a wall and draw its own error bars.

Edit the cells marked ✏️; the checker under each one turns green when your code is right. Hints open one at a time.""",
            "ex1_md": """## ✏️ 1 · The Kalman filter in one dimension

**`kf1_predict(mu, P, u, Q)`**: the belief is a bell curve with mean `mu` and variance `P`. The robot moves by `u`, with noise of variance `Q`. Return the predicted `(mu_bar, P_bar)`: means add, variances add.

**`kf1_update(mu_bar, P_bar, z, R)`**: a reading `z` arrives, with noise variance `R`. Return `(mu, P, K)`:

K = P⁻ / (P⁻ + R)  μ = μ⁻ + K (z − μ⁻)  P = (1 − K) P⁻""",
            "ex1_h1": 'Predict is one line: `return mu + u, P + Q`.',
            "ex1_h2": 'Compute `K` first, then use it twice. Remember these are **variances** (σ²): a 3 mm probe has R = 9.',
            "ex1_a": """```python
# kf1_predict
return mu + u, P + Q

# kf1_update
K = P_bar / (P_bar + R)
return mu_bar + K * (z - mu_bar), (1 - K) * P_bar, K
```""",
            "ex1_after": 'Row 2 is the page’s Predict question: two equally good rulers, 100 and 110 mm, give 105 mm with variance 50, that is σ = 7.1 mm. Row 3: a sensor with a huge R gets K ≈ 0, and the filter simply ignores it.',
            "ex2_md": """## ✏️ 2 · A gate for surprises

**`gate(mu_bar, P_bar, z, R)`** measures the surprise in standard deviations: score = |z − μ⁻| / √(P⁻ + R). Return `(score, accept)`, where `accept` is True when the score is at most `GATE` = 2.7.""",
            "ex2_h1": '`np.sqrt(P_bar + R)` is the standard deviation of the innovation. `abs(...)` makes the score positive either way.',
            "ex2_a": """```python
score = abs(z - mu_bar) / np.sqrt(P_bar + R)
return float(score), bool(score <= GATE)
```""",
            "ex2_after": 'In the reward, the wall has an opening. When a probe reaches into it, the reading is far beyond anything the filter expects, and your gate throws it away instead of dragging the estimate into the gap.',
            "ex3_md": """## ✏️ 3 · The update with matrices

**`kf_update(mu, Sigma, z, H, R)`**: the same update for a whole state at once. The inputs are already NumPy arrays of the right shapes. Compute:

S = H Σ Hᵀ + R  K = Σ Hᵀ S⁻¹  μ′ = μ + K (z − H μ)  Σ′ = (I − K H) Σ

and return `(mu_new, Sigma_new)`.""",
            "ex3_h1": '`@` is matrix multiplication, `.T` is the transpose, `np.linalg.inv(S)` the inverse, `np.eye(n)` the identity.',
            "ex3_h2": 'Shapes: Σ is n×n, H is m×n, so H Σ Hᵀ is m×m like R, and K = Σ Hᵀ S⁻¹ is n×m. `z - H @ mu` has m entries.',
            "ex3_a": """```python
S = H @ Sigma @ H.T + R
K = Sigma @ H.T @ np.linalg.inv(S)
mu_new = mu + K @ (z - H @ mu)
Sigma_new = (np.eye(len(mu)) - K @ H) @ Sigma
return mu_new, Sigma_new
```""",
            "ex3_cols": 'The checker flattens the answer: the new mean (2 numbers), then the new Σ row by row (4 numbers).',
            "ex3_after": 'Compare rows 1 and 2. The probe and the surprise are the same; only the link in Σ differs. With the link, p<sub>x</sub> moves by 5.5 mm although the probe only sees p<sub>y</sub>. Without it, p<sub>x</sub> does not move at all.',
            "ex4_md": """## ✏️ 4 · Resampling a particle filter

**`systematic_resample(weights, u0)`**: line the particles’ weights up end to end on [0, 1] (their running total, `np.cumsum`). Place N evenly spaced pointers at (u0 + m) / N for m = 0 … N−1. For each pointer, return the index of the particle whose slice it falls into. Heavy particles get several pointers; very light ones may get none.""",
            "ex4_h1": '`np.searchsorted(c, x, side="right")` returns the first index whose running total is **greater than** x, which is exactly the slice x falls into.',
            "ex4_h2": 'Rounding can leave the last running total at 0.9999999; set `c[-1] = 1.0` so the last pointer always lands inside.',
            "ex4_a": """```python
N = len(weights)
c = np.cumsum(weights)
c[-1] = 1.0
return [int(np.searchsorted(c, (u0 + m) / N, side="right")) for m in range(N)]
```""",
            "ex4_after": 'On 1000 random weights, every particle was copied within **{e:.2f}** of N × its weight. That is why systematic resampling is preferred to drawing N independent random numbers: it adds almost no extra randomness.',
            "r1_md": """## ★ Reward · Your filter along a wall

A simulated robot walks 13 × 100 mm along a side wall (its real scale is 1.08, it veers and slips), then probes a front wall if it can reach it. Halfway, it probes, steps 50 mm towards the wall, and probes again. The wall has an opening between 1000 and 1150 mm.

Everything runs on **your** functions: `kf_update` for the EKF updates, `gate` on every side probe, and `systematic_resample` inside a 400-particle filter.""",
            "r_every": 'side probe every … steps',
            "r_gyro": 'gyro on',
            "r_seed": 'random run',
            "r1_done": 'Final position error: dead reckoning **{dr:.0f} mm**, your EKF **{kf:.1f} mm** (particle mean: {pf:.1f} mm). The EKF says σ = {sx:.1f} mm along the wall and {sy:.1f} mm across it; {honest} Scale learned: **{s:.3f} ± {ss:.3f}** (true 1.08). Your gate rejected {rej} of {n} side probes.\n\nTry probing less often, switching the gyro off, or several random runs.',
            "r1_honest": 'the true position is inside its 2σ box, so its error bars were honest.',
            "r1_not_honest": 'the true position is **outside** its 2σ box this time: an overconfident filter. Try other runs; it should happen in only about 1 run in 10.',
            "robot_md": """## 🤖 Bonus · On the real robot

1. Put the robot about 20 cm from a straight wall, parallel to it. Measure the distance with a ruler.
2. Walk it forward in steps of 10 cm (commanded). After every second step, stop and measure the distance to the wall again: these are your probes, with √R ≈ 2 mm for a careful ruler.
3. Run `kf1_predict` for every step (choose √Q from how much it drifted sideways in Stage 6’s tests) and `kf1_update` for every measurement. Plot μ ± 2σ against your measurements.
4. Is the true distance inside ±2σ about 95% of the time? If it is outside much more often, your Q is too small.""",
            "outro": """## What you just learned
- **Predict spreads, update squeezes.** Variances add when you move; inverse variances add when you measure.
- **The gain is a trust ratio.** K = P⁻ / (P⁻ + R): believe the measurement as much as it deserves, no more.
- **Surprise can be measured.** |r| / √S beyond about 2.7 says the model, not the robot, is wrong.
- **Covariance carries corrections** to quantities a sensor never sees, which is how a probe teaches the robot its own scale.
- **Particles** handle the shapes a bell curve cannot, at the price of many samples.

This was the last stage of the core course. From here: mapping (SLAM), simulation, CPGs and learning. The [Stage 9 page](../index.html) has a short guide to each.""",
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
            "crumb": '阶段 9 · 我在哪？状态估计 · 练习',
            "intro": """# 我在哪？有多确定？

这个 notebook 配合[阶段 9 页面](../index.html)。你会从最小的零件开始搭一个 Kalman 滤波器，然后让它沿墙跟踪一个仿真机器人，并画出自己的误差范围。

编辑标有 ✏️ 的格子；每个格子下面的检查器在你写对时变绿。提示一次打开一条。""",
            "ex1_md": """## ✏️ 1 · 一维 Kalman 滤波

**`kf1_predict(mu, P, u, Q)`**：belief 是均值为 `mu`、方差为 `P` 的钟形曲线。机器人移动 `u`，噪声方差为 `Q`。返回预测的 `(mu_bar, P_bar)`：均值相加，方差相加。

**`kf1_update(mu_bar, P_bar, z, R)`**：来了一个读数 `z`，噪声方差为 `R`。返回 `(mu, P, K)`：

K = P⁻ / (P⁻ + R)  μ = μ⁻ + K (z − μ⁻)  P = (1 − K) P⁻""",
            "ex1_h1": 'Predict 只有一行：`return mu + u, P + Q`。',
            "ex1_h2": '先算 `K`，再用两次。记住这些都是**方差**（σ²）：3 mm 的探测对应 R = 9。',
            "ex1_a": """```python
# kf1_predict
return mu + u, P + Q

# kf1_update
K = P_bar / (P_bar + R)
return mu_bar + K * (z - mu_bar), (1 - K) * P_bar, K
```""",
            "ex1_after": '第 2 行就是页面上“先猜”的问题：两把同样好的尺子读 100 和 110 mm，得到 105 mm，方差 50，即 σ = 7.1 mm。第 3 行：R 极大的传感器得到 K ≈ 0，滤波器直接无视它。',
            "ex2_md": """## ✏️ 2 · 给意外设一道 gate

**`gate(mu_bar, P_bar, z, R)`** 以标准差为单位衡量意外程度：score = |z − μ⁻| / √(P⁻ + R)。返回 `(score, accept)`，score 不超过 `GATE` = 2.7 时 `accept` 为 True。""",
            "ex2_h1": '`np.sqrt(P_bar + R)` 是新息的标准差。`abs(...)` 让 score 无论正负都是正数。',
            "ex2_a": """```python
score = abs(z - mu_bar) / np.sqrt(P_bar + R)
return float(score), bool(score <= GATE)
```""",
            "ex2_after": '在奖励部分，墙上有一个缺口。探测伸进缺口时，读数远远超出滤波器的预期，你的 gate 会把它丢掉，而不是把估计拖进缺口里。',
            "ex3_md": """## ✏️ 3 · 矩阵形式的 update

**`kf_update(mu, Sigma, z, H, R)`**：同样的 update，一次处理整个状态。输入已经是形状正确的 NumPy 数组。计算：

S = H Σ Hᵀ + R  K = Σ Hᵀ S⁻¹  μ′ = μ + K (z − H μ)  Σ′ = (I − K H) Σ

返回 `(mu_new, Sigma_new)`。""",
            "ex3_h1": '`@` 是矩阵乘法，`.T` 是转置，`np.linalg.inv(S)` 是逆矩阵，`np.eye(n)` 是单位矩阵。',
            "ex3_h2": '形状：Σ 是 n×n，H 是 m×n，所以 H Σ Hᵀ 和 R 一样是 m×m，K = Σ Hᵀ S⁻¹ 是 n×m。`z - H @ mu` 有 m 个元素。',
            "ex3_a": """```python
S = H @ Sigma @ H.T + R
K = Sigma @ H.T @ np.linalg.inv(S)
mu_new = mu + K @ (z - H @ mu)
Sigma_new = (np.eye(len(mu)) - K @ H) @ Sigma
return mu_new, Sigma_new
```""",
            "ex3_cols": '检查器把答案展平：新均值（2 个数），然后新 Σ 逐行（4 个数）。',
            "ex3_after": '比较第 1、2 行。探测和意外都一样，只有 Σ 里的关联不同。有关联时，p<sub>x</sub> 移动了 5.5 mm，尽管探测只看得到 p<sub>y</sub>。没有关联时，p<sub>x</sub> 一点也不动。',
            "ex4_md": """## ✏️ 4 · 粒子滤波的重采样

**`systematic_resample(weights, u0)`**：把粒子的权重首尾相接排在 [0, 1] 上（累计和，`np.cumsum`）。在 (u0 + m) / N（m = 0 … N−1）放 N 个等间距的指针。对每个指针，返回它落在哪个粒子的那一段里。重的粒子会分到好几个指针；很轻的可能一个也分不到。""",
            "ex4_h1": '`np.searchsorted(c, x, side="right")` 返回第一个累计和**大于** x 的下标，正好就是 x 落入的那一段。',
            "ex4_h2": '舍入误差可能让最后一个累计和是 0.9999999；设 `c[-1] = 1.0`，保证最后一个指针一定落在里面。',
            "ex4_a": """```python
N = len(weights)
c = np.cumsum(weights)
c[-1] = 1.0
return [int(np.searchsorted(c, (u0 + m) / N, side="right")) for m in range(N)]
```""",
            "ex4_after": '在 1000 个随机权重上，每个粒子被复制的次数与 N × 权重之差都在 **{e:.2f}** 以内。这就是为什么系统重采样比抽 N 个独立随机数更受欢迎：它几乎不增加额外的随机性。',
            "r1_md": """## ★ 奖励 · 你的滤波器沿墙走

仿真机器人沿侧墙走 13 × 100 mm（真实比例 1.08，会偏航和侧滑），最后如果够得着就探前墙。走到一半时，它探一次、朝墙横移 50 mm、再探一次。墙在 1000 到 1150 mm 之间有一个缺口。

所有东西都跑在**你的**函数上：EKF 的 update 用 `kf_update`，每次侧探都过 `gate`，400 个粒子的滤波器里用 `systematic_resample`。""",
            "r_every": '每隔几步侧探一次',
            "r_gyro": '陀螺仪开',
            "r_seed": '随机试验',
            "r1_done": '最终位置误差：航位推算 **{dr:.0f} mm**，你的 EKF **{kf:.1f} mm**（粒子均值：{pf:.1f} mm）。EKF 报告沿墙 σ = {sx:.1f} mm，垂直墙 {sy:.1f} mm；{honest}学到的比例：**{s:.3f} ± {ss:.3f}**（真值 1.08）。你的 gate 在 {n} 次侧探中拒绝了 {rej} 次。\n\n试试少探几次、关掉陀螺仪，或者换几次随机试验。',
            "r1_honest": '真实位置在它的 2σ 框以内，所以它的误差范围是诚实的。',
            "r1_not_honest": '这次真实位置在它的 2σ 框**以外**：一个过度自信的滤波器。换几次试试；这种情况大约 10 次里只该出现 1 次。',
            "robot_md": """## 🤖 附加 · 在真机器人上

1. 把机器人放在离一面直墙约 20 cm 的地方，和墙平行。用尺子量距离。
2. 让它按 10 cm（指令值）一步向前走。每走两步停下，再量一次到墙的距离：这就是你的探测，仔细用尺子量的话 √R ≈ 2 mm。
3. 每一步调用 `kf1_predict`（√Q 根据阶段 6 测试中它侧向偏了多少来选），每次测量调用 `kf1_update`。把 μ ± 2σ 和你的测量值画在一起。
4. 真实距离大约 95% 的时候落在 ±2σ 以内吗？如果落在外面的次数多得多，说明你的 Q 太小了。""",
            "outro": """## 你刚学到的
- **Predict 让分布变宽，update 让它变窄。**移动时方差相加；测量时方差的倒数相加。
- **增益是一个信任比例。**K = P⁻ / (P⁻ + R)：测量值得信多少就信多少，不多不少。
- **意外可以度量。**|r| / √S 超过约 2.7，说明错的是模型，不是机器人。
- **协方差会把修正传给传感器看不到的量**，探测就是这样教会机器人认识自己的比例。
- **粒子**能处理钟形曲线表示不了的形状，代价是要很多样本。

这是核心课程的最后一个阶段。接下来可以去：建图（SLAM）、仿真、CPG 和学习。[阶段 9 页面](../index.html)对每一条都有简短指引。""",
        },
    }
    return (TEXT,)


if __name__ == "__main__":
    app.run()
