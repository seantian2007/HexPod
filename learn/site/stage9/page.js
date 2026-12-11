/* Stage 9 widgets: hero EKF, bell curve, histogram Bayes filter, 1D Kalman update, EKF vs particle filter. */
(() => {
  const $ = id => document.getElementById(id);
  const C = Site.C, t = Site.t, D = Site.D2R, { seg, dot, label } = Site.cv;
  const tile = (k, v) => `<div><span class="k">${k}</span>${v}</div>`;
  const watch = (el, fn) => new IntersectionObserver(es => es.forEach(e => fn(e.isIntersecting))).observe(el);
  const pressSeg = (box, attr, fn) => box.querySelectorAll('button').forEach(b => b.addEventListener('click', () => {
    box.querySelectorAll('button').forEach(x => x.setAttribute('aria-pressed', x === b));
    fn(b.dataset[attr]);
  }));
  function rng(seed) {
    let a = seed >>> 0;
    const u = () => { a = (a + 0x6D2B79F5) >>> 0; let x = a; x = Math.imul(x ^ (x >>> 15), x | 1); x ^= x + Math.imul(x ^ (x >>> 7), x | 61); return ((x ^ (x >>> 14)) >>> 0) / 4294967296; };
    const n = () => Math.sqrt(-2 * Math.log(1 - u())) * Math.cos(2 * Math.PI * u());
    return { u, n };
  }

  /* ---------- small matrix helpers (4×4 and 2×2 as arrays of rows) ---------- */
  const mm = (A, B) => A.map(r => B[0].map((_, j) => r.reduce((s, v, k) => s + v * B[k][j], 0)));
  const tr = A => A[0].map((_, j) => A.map(r => r[j]));
  const add = (A, B) => A.map((r, i) => r.map((v, j) => v + B[i][j]));
  const eye = n => Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => +(i === j)));

  /* ---------- the corridor simulation shared by the hero and Step 7 ----------
     state (px, py, ψ, s); side wall along y = 0 (on the robot's right), front wall at x = FRONT. */
  const FRONT = 1500, REACH = 350, R_PROBE = 9, S_TRUE = 1.08, N_PART = 600;
  class Corridor {
    constructor(seed, gyro = true, withPf = true) { this.seed = seed; this.gyro = gyro; this.withPf = withPf; this.reset(); }
    reset() {
      const R = this.R = rng(this.seed);
      this.truth = { x: 0, y: 200, psi: 0 };
      this.mu = [0, 200, 0, 1];
      this.S = [[25, 0, 0, 0], [0, 25, 0, 0], [0, 0, (1 * D) ** 2, 0], [0, 0, 0, 0.0025]];
      this.P = this.withPf ? Array.from({ length: N_PART }, () => [5 * R.n(), 200 + 5 * R.n(), 1 * D * R.n(), 1 + 0.05 * R.n()]) : [];
      this.W = this.P.map(() => 1 / N_PART);
      this.n = 0; this.msg = ''; this.flash = null; this.trail = [[0, 200]];
    }
    move(dx, dy) {
      const R = this.R, T = this.truth, sPsi = (this.gyro ? 0.3 : 4) * D;
      // truth: scaled step, sideways slip, a small random veer
      const c = Math.cos(T.psi), s = Math.sin(T.psi), len = Math.hypot(dx, dy) / 100;
      const bx = S_TRUE * dx + 2 * len * R.n(), by = S_TRUE * dy + (4 * R.n() - 1) * len;
      T.x += bx * c - by * s; T.y += bx * s + by * c;
      const veer = 2 * D * R.n(); T.psi += veer;
      const dpsi = this.gyro ? veer + 0.3 * D * R.n() : 0;    // what the estimator believes about the turn
      // EKF predict
      const [px, py, ps, sc] = this.mu, cc = Math.cos(ps), ss = Math.sin(ps);
      const wx = dx * cc - dy * ss, wy = dx * ss + dy * cc;
      this.mu = [px + sc * wx, py + sc * wy, ps + dpsi, sc];
      const F = [[1, 0, -sc * wy, wx], [0, 1, sc * wx, wy], [0, 0, 1, 0], [0, 0, 0, 1]];
      const ql = 4 * len, qf = 2 * len;                       // slip across and along the step (mm)
      const Qp = mm(mm([[cc, -ss], [ss, cc]], [[qf * qf, 0], [0, ql * ql]]), [[cc, ss], [-ss, cc]]);
      const Q = [[Qp[0][0], Qp[0][1], 0, 0], [Qp[1][0], Qp[1][1], 0, 0], [0, 0, sPsi * sPsi, 0], [0, 0, 0, 0.005 ** 2]];
      this.S = add(mm(mm(F, this.S), tr(F)), Q);
      // particles: each draws its own noise
      for (const p of this.P) {
        p[3] += 0.005 * R.n();
        const pc = Math.cos(p[2]), psn = Math.sin(p[2]);
        const ax = p[3] * dx + qf * R.n(), ay = p[3] * dy + ql * R.n();
        p[0] += ax * pc - ay * psn; p[1] += ax * psn + ay * pc;
        p[2] += dpsi + sPsi * R.n();
      }
      this.n++; this.trail.push([T.x, T.y]); this.msg = '';
    }
    update(H, z, hOf) {
      const Ht = tr([H]), Sx = mm(mm([H], this.S), Ht)[0][0] + R_PROBE;
      const K = mm(this.S, Ht).map(r => r[0] / Sx), r = z - hOf(this.mu);
      this.mu = this.mu.map((v, i) => v + K[i] * r);
      const KH = K.map(k => H.map(h => k * h));
      this.S = mm(add(eye(4), KH.map(row => row.map(v => -v))), this.S);
      this.weigh(p => Math.exp(-((z - hOf(p)) ** 2) / (2 * R_PROBE)));
    }
    weigh(lik) {
      if (!this.withPf) return;
      let sum = 0;
      this.W = this.W.map((w, i) => { const v = w * lik(this.P[i]); sum += v; return v; });
      if (sum < 1e-300) { this.W = this.W.map(() => 1 / N_PART); return; }
      this.W = this.W.map(w => w / sum);
      if (this.neff() < N_PART / 2) this.resample();
    }
    neff() { return 1 / this.W.reduce((s, w) => s + w * w, 0); }
    resample() {
      const R = this.R, out = [], u0 = R.u() / N_PART;
      let c = this.W[0], i = 0;
      for (let m = 0; m < N_PART; m++) {
        const u = u0 + m / N_PART;
        while (u > c && i < N_PART - 1) { i++; c += this.W[i]; }
        const p = this.P[i];
        out.push([p[0] + 1.5 * R.n(), p[1] + 1.5 * R.n(), p[2] + 0.1 * D * R.n(), p[3] + 0.002 * R.n()]); // a little jitter
      }
      this.P = out; this.W = out.map(() => 1 / N_PART);
    }
    side() {
      const z = this.truth.y + 3 * this.R.n();
      this.update([0, 1, 0, 0], z, x => x[1]);
      this.n++; this.flash = { k: 'side', at: [this.truth.x, 0] }; this.msg = '';
    }
    front() {
      const d = FRONT - this.truth.x;
      this.n++;
      if (d > REACH) {
        // a miss is information too: particles that should have touched lose weight (EKF cannot use it)
        this.weigh(p => (FRONT - p[0] <= REACH ? 0.05 : 1));
        this.flash = { k: 'miss', at: [this.truth.x + REACH, this.truth.y] }; this.msg = 'miss';
        return;
      }
      this.update([-1, 0, 0, 0], d + 3 * this.R.n(), x => FRONT - x[0]);
      this.flash = { k: 'front', at: [FRONT, this.truth.y] }; this.msg = '';
    }
  }
  /* 2σ ellipse of the position block of Σ */
  function ellipse(ctx, X, Y, mu, S, k, color, fill) {
    const a = S[0][0], b = S[0][1], d = S[1][1], tr2 = (a + d) / 2, det = a * d - b * b;
    const l1 = tr2 + Math.sqrt(Math.max(0, tr2 * tr2 - det)), l2 = Math.max(0, tr2 - Math.sqrt(Math.max(0, tr2 * tr2 - det)));
    const ang = Math.abs(b) < 1e-12 ? (a >= d ? 0 : Math.PI / 2) : Math.atan2(l1 - a, b);
    ctx.beginPath();
    for (let i = 0; i <= 64; i++) {
      const th = i / 64 * 2 * Math.PI, ex = k * Math.sqrt(l1) * Math.cos(th), ey = k * Math.sqrt(l2) * Math.sin(th);
      const wx = mu[0] + ex * Math.cos(ang) - ey * Math.sin(ang), wy = mu[1] + ex * Math.sin(ang) + ey * Math.cos(ang);
      i ? ctx.lineTo(X(wx), Y(wy)) : ctx.moveTo(X(wx), Y(wy));
    }
    ctx.globalAlpha = 0.35; ctx.fillStyle = fill; ctx.fill(); ctx.globalAlpha = 1; ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.stroke();
  }
  function robot(ctx, p, psi, r, color) {
    const [x, y] = p;
    ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(x + r * 1.5 * Math.cos(-psi), y + r * 1.5 * Math.sin(-psi));
    ctx.lineTo(x + r * Math.cos(-psi + 2.4), y + r * Math.sin(-psi + 2.4));
    ctx.lineTo(x + r * Math.cos(-psi - 2.4), y + r * Math.sin(-psi - 2.4));
    ctx.closePath(); ctx.fill();
  }
  function drawCorridor(ctx, W, H, sim, { x0, sc, yb, view = 'both', front = true }) {
    const X = x => x0 + x * sc, Y = y => yb - y * sc;
    ctx.clearRect(0, 0, W, H);
    // walls
    ctx.fillStyle = C.line; ctx.fillRect(0, yb, W, 8);
    if (front && X(FRONT) < W) ctx.fillRect(X(FRONT), 0, 8, yb + 8);
    for (let m = 0; m <= FRONT; m += 250) { seg(ctx, [X(m), yb + 8], [X(m), yb + 14], C.muted, 1); label(ctx, `${m}`, [X(m), yb + 28], C.muted, 11, 'center'); }
    // true path
    ctx.strokeStyle = C.muted; ctx.lineWidth = 1; ctx.setLineDash([3, 4]); ctx.beginPath();
    sim.trail.forEach((p, k) => k ? ctx.lineTo(X(p[0]), Y(p[1])) : ctx.moveTo(X(p[0]), Y(p[1]))); ctx.stroke(); ctx.setLineDash([]);
    if (view !== 'pf') {
      ellipse(ctx, X, Y, sim.mu, sim.S, 2, C.blue, C.blueSoft + '');
      ctx.globalAlpha = 1;
      dot(ctx, [X(sim.mu[0]), Y(sim.mu[1])], 4, C.blue);
    }
    if (view !== 'ekf') {
      ctx.fillStyle = C.accent; ctx.globalAlpha = 0.45;
      for (let i = 0; i < sim.P.length; i += 1) { const p = sim.P[i]; ctx.fillRect(X(p[0]) - 1.2, Y(p[1]) - 1.2, 2.4, 2.4); }
      ctx.globalAlpha = 1;
    }
    robot(ctx, [X(sim.truth.x), Y(sim.truth.y)], sim.truth.psi, 9, C.ink);
    if (sim.flash) {
      const f = sim.flash, col = f.k === 'miss' ? C.bad : C.accent;
      seg(ctx, [X(sim.truth.x), Y(sim.truth.y)], [X(f.at[0]), Y(f.at[1])], col, 2.5, f.k === 'miss' ? [5, 4] : []);
      dot(ctx, [X(f.at[0]), Y(f.at[1])], 6, col);
    }
    return { X, Y };
  }

  /* ---------- hero: walk, probe, repeat ---------- */
  {
    const cv = $('hero9'), ctx = cv.getContext('2d');
    const script = ['w', 'w', 'w', 'w', 'p', 'w', 'w', 'w', 'p', 'w', 'w', 'p', '-', '-'];
    const sim = new Corridor(21, false, false);
    let on = false, k = 0, last = performance.now();
    if (Site.reduceMotion) { ['w', 'w', 'w', 'w', 'p', 'w', 'w'].forEach(a => a === 'w' ? sim.move(100, 0) : sim.side()); }
    function draw(now) {
      if (on && !Site.reduceMotion && now - last > 750) {
        last = now;
        const a = script[k % script.length];
        if (k % script.length === 0) sim.reset();
        if (a === 'w') sim.move(100, 0); else if (a === 'p') sim.side(); else sim.flash = null;
        if (a === 'w') sim.flash = null;
        k++;
      }
      drawCorridor(ctx, cv.width, cv.height, sim, { x0: 30, sc: 0.55, yb: cv.height - 70, view: 'ekf', front: false });
      label(ctx, `σ⊥ = ${Math.sqrt(sim.S[1][1]).toFixed(1)} mm`, [24, 40], C.blue, 15);
      label(ctx, `σ∥ = ${Math.sqrt(sim.S[0][0]).toFixed(1)} mm`, [24, 64], C.blue, 15);
      if (on && !Site.reduceMotion) requestAnimationFrame(draw);
    }
    watch(cv, v => { on = v; if (v) requestAnimationFrame(draw); });
    Site.onTheme(() => draw(performance.now()));
    draw(performance.now());
  }

  /* ---------- Step 1: the bell curve in the SVG ---------- */
  {
    const p = $('gpath');
    if (p) {
      let d = '';
      for (let i = 0; i <= 120; i++) { const x = 40 + i * 680 / 120, u = (x - 380) / 88; d += `${i ? 'L' : 'M'}${x.toFixed(1)} ${(210 - 170 * Math.exp(-u * u / 2)).toFixed(1)} `; }
      p.setAttribute('d', d);
    }
  }

  /* ---------- Step 2: histogram Bayes filter ---------- */
  {
    const cv = $('bayes'), ctx = cv.getContext('2d'), hit = $('bHit');
    const L = 1500, NB = 150, GAPS = [[200, 300], [600, 850], [1100, 1150]];
    const wallAt = x => !GAPS.some(([a, b]) => x >= a && x < b);
    let R, truth, bel, n, last;
    function reset() { R = rng(9); truth = 80; bel = new Array(NB).fill(1 / NB); n = 0; last = null; draw(); }
    function step() {
      if (truth > L - 80) return;
      truth += 50 + 8 * R.n();
      const sh = new Array(NB).fill(0), ker = [-2, -1, 0, 1, 2].map(k => Math.exp(-k * k / 2)), ks = ker.reduce((a, b) => a + b, 0);
      bel.forEach((v, i) => ker.forEach((w, j) => { const k = i + 5 + j - 2; if (k >= 0 && k < NB) sh[k] += v * w / ks; }));
      const tot = sh.reduce((a, b) => a + b, 0); bel = sh.map(v => v / tot); n++; last = null; draw();
    }
    function probe() {
      const h = +hit.value, real = wallAt(truth), read = R.u() < h ? real : !real;
      bel = bel.map((v, i) => v * (wallAt((i + 0.5) * 10) === read ? h : 1 - h));
      const s = bel.reduce((a, b) => a + b, 0); bel = bel.map(v => v / s);
      n++; last = read; draw();
    }
    function draw() {
      const W = cv.width, H = cv.height, x0 = 40, sx = (W - 80) / L, X = x => x0 + x * sx;
      ctx.clearRect(0, 0, W, H);
      // wall with gaps
      for (let x = 0; x < L; x += 10) if (wallAt(x + 5)) { ctx.fillStyle = C.line; ctx.fillRect(X(x), 30, 10 * sx + 0.5, 14); }
      robot(ctx, [X(truth), 62], -Math.PI / 2 * 0 + 0, 9, C.ink);
      if (last != null) {
        seg(ctx, [X(truth), 56], [X(truth), 46], last ? C.good : C.bad, 3);
        label(ctx, t(last ? 'k_hitW' : 'k_hitN'), [X(truth) + 14, 66], last ? C.good : C.bad, 12);
      }
      const base = H - 40, top = 100, mx = Math.max(...bel);
      seg(ctx, [x0, base], [W - 40, base], C.line, 1.2);
      bel.forEach((v, i) => { const h = (base - top) * v / mx; ctx.fillStyle = C.blue; ctx.fillRect(X(i * 10) + 0.5, base - h, 10 * sx - 1, h); });
      for (let m = 0; m <= L; m += 250) label(ctx, `${m} mm`, [X(m), base + 22], C.muted, 11, 'center');
      seg(ctx, [X(truth), top - 10], [X(truth), base], C.ink, 1.2, [3, 4]);
      let best = 0, mean = 0, v2 = 0; bel.forEach((v, i) => { if (v > bel[best]) best = i; mean += v * (i + 0.5) * 10; });
      bel.forEach((v, i) => { v2 += v * ((i + 0.5) * 10 - mean) ** 2; });
      $('bayesKv').innerHTML = [tile(t('k_step'), n), tile(t('k_best'), `${best * 10 + 5} mm`), tile(t('k_truth'), `${truth.toFixed(0)} mm`), tile(t('k_spread'), `${Math.sqrt(v2).toFixed(0)} mm`)].join('');
    }
    $('bStep').addEventListener('click', step); $('bProbe').addEventListener('click', probe); $('bReset').addEventListener('click', reset);
    Site.slider(hit, v => `${Math.round(v * 100)}%`);
    Site.onLang(draw); Site.onTheme(draw); reset();
  }

  /* ---------- Step 3: one-dimensional update ---------- */
  {
    const cv = $('kf1'), ctx = cv.getContext('2d'), sp = $('kSp'), sz = $('kZ'), sr = $('kR');
    function draw() {
      const sb = +sp.value, z = +sz.value, r = +sr.value, W = cv.width, H = cv.height;
      const Pb = sb * sb, R = r * r, K = Pb / (Pb + R), mu = K * z, P = (1 - K) * Pb, sig = Math.sqrt(P), gate = Math.abs(z) / Math.sqrt(Pb + R);
      ctx.clearRect(0, 0, W, H);
      const x0 = 50, x1 = W - 30, base = H - 40, top = 24, xr = 80, X = x => x0 + (x + xr) / (2 * xr) * (x1 - x0);
      const pdf = (x, m, s) => Math.exp(-((x - m) ** 2) / (2 * s * s)) / s;
      const peak = Math.max(1 / sb, 1 / r, 1 / sig);
      const curve = (m, s, color, w, fill) => {
        ctx.beginPath();
        for (let i = 0; i <= 400; i++) { const x = -xr + i * 2 * xr / 400, y = base - (base - top) * pdf(x, m, s) / peak; i ? ctx.lineTo(X(x), y) : ctx.moveTo(X(x), y); }
        if (fill) { ctx.lineTo(X(xr), base); ctx.lineTo(X(-xr), base); ctx.closePath(); ctx.fillStyle = fill; ctx.fill(); }
        else { ctx.strokeStyle = color; ctx.lineWidth = w; ctx.stroke(); }
      };
      seg(ctx, [x0, base], [x1, base], C.line, 1.2);
      for (let m = -80; m <= 80; m += 20) label(ctx, `${m}`, [X(m), base + 20], C.muted, 11, 'center');
      label(ctx, 'mm', [x1, base - 8], C.muted, 11, 'right');
      curve(0, sb, C.blue, 2.5); curve(z, r, C.muted, 2); curve(mu, sig, C.accent, 0, C.accentSoft); curve(mu, sig, C.accent, 3);
      seg(ctx, [X(0), top], [X(0), base], C.blue, 1, [4, 4]); seg(ctx, [X(z), top], [X(z), base], C.muted, 1, [4, 4]); seg(ctx, [X(mu), top], [X(mu), base], C.accent, 1.5);
      label(ctx, 'μ⁻', [X(0) - 6, top + 4], C.blue, 14, 'right'); label(ctx, 'z', [X(z) + 6, top + 4], C.muted, 14); label(ctx, 'μ', [X(mu) + 6, top + 22], C.accent, 14);
      $('kf1Kv').innerHTML = [tile(t('k_K'), K.toFixed(3)), tile(t('k_mu'), `${mu.toFixed(1)} mm`), tile(t('k_sig'), `${sig.toFixed(2)} mm`),
        tile(t('k_gate'), `<span style="color:${gate > 2.7 ? C.bad : C.good}">${gate.toFixed(2)}${gate > 2.7 ? ' ✗' : ' ✓'}</span>`)].join('');
    }
    Site.slider(sp, v => `${v} mm`, draw); Site.slider(sz, v => `${v} mm`, draw); Site.slider(sr, v => `${v} mm`, draw);
    Site.onLang(draw); Site.onTheme(draw);
  }

  /* ---------- Step 7: EKF vs particle filter ---------- */
  {
    const cv = $('ekf'), ctx = cv.getContext('2d');
    let gyro = true, view = 'both';
    let sim = new Corridor(5, gyro, true);
    function draw() {
      const W = cv.width, H = cv.height;
      drawCorridor(ctx, W, H, sim, { x0: 30, sc: (W - 70) / 1550, yb: H - 50, view });
      if (sim.msg === 'miss') label(ctx, t('k_missF'), [W - 40, 30], C.bad, 13, 'right');
      const ss = Math.sqrt(sim.S[3][3]);
      $('ekfKv').innerHTML = [tile(t('k_steps'), sim.n), tile(t('k_sx'), `${Math.sqrt(sim.S[0][0]).toFixed(1)} mm`), tile(t('k_sy'), `${Math.sqrt(sim.S[1][1]).toFixed(1)} mm`),
        tile(t('k_s'), `${sim.mu[3].toFixed(3)} ± ${ss.toFixed(3)}`), tile(t('k_neff'), Math.round(sim.neff()))].join('');
    }
    $('eWalk').addEventListener('click', () => { if (sim.truth.x < FRONT - 160) sim.move(100, 0); draw(); });
    $('eSide').addEventListener('click', () => { sim.side(); draw(); });
    $('eStrafe').addEventListener('click', () => { if (sim.truth.y > 90) sim.move(0, -50); draw(); });
    $('eFront').addEventListener('click', () => { sim.front(); draw(); });
    $('eReset').addEventListener('click', () => { sim = new Corridor(5 + Math.floor(Math.random() * 1000), gyro, true); draw(); });
    pressSeg($('eView'), 'm', m => { view = m; draw(); });
    pressSeg($('eGyro'), 'm', m => { gyro = m === 'on'; sim = new Corridor(5, gyro, true); draw(); });
    Site.onLang(draw); Site.onTheme(draw); draw();
  }
})();
