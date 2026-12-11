/* Stage 8 widgets: hero tilt, accelerometer tilt, gyro integration, complementary filter, leveling loop, contact probe. */
(() => {
  const $ = id => document.getElementById(id);
  const C = Site.C, t = Site.t, D = Site.D2R, { seg, dot, label, arrow } = Site.cv;
  const G = 9.81, DT = 0.02;
  const tile = (k, v) => `<div><span class="k">${k}</span>${v}</div>`;
  const watch = (el, fn) => new IntersectionObserver(es => es.forEach(e => fn(e.isIntersecting))).observe(el);
  const pressSeg = (box, attr, fn) => box.querySelectorAll('button').forEach(b => b.addEventListener('click', () => {
    box.querySelectorAll('button').forEach(x => x.setAttribute('aria-pressed', x === b));
    fn(b.dataset[attr]);
  }));
  /* seeded random numbers, so every redraw shows the same noise */
  function rng(seed) {
    let a = seed >>> 0;
    const u = () => { a = (a + 0x6D2B79F5) >>> 0; let x = a; x = Math.imul(x ^ (x >>> 15), x | 1); x ^= x + Math.imul(x ^ (x >>> 7), x | 61); return ((x ^ (x >>> 14)) >>> 0) / 4294967296; };
    const n = () => Math.sqrt(-2 * Math.log(1 - u())) * Math.cos(2 * Math.PI * u());
    return { u, n };
  }
  const fmtDeg = v => `${v >= 0 ? '' : '−'}${Math.abs(v).toFixed(1)}°`;

  /* plot frame: maps (t, y) to the canvas */
  function frame(ctx, { x0, x1, y0, y1, T, ymin, ymax, yStep, tStep, tUnit = 's', yUnit = '°' }) {
    const X = s => x0 + s / T * (x1 - x0), Y = v => y1 - (v - ymin) / (ymax - ymin) * (y1 - y0);
    for (let v = Math.ceil(ymin / yStep) * yStep; v <= ymax + 1e-9; v += yStep) {
      seg(ctx, [x0, Y(v)], [x1, Y(v)], Math.abs(v) < 1e-9 ? C.line : C.grid, Math.abs(v) < 1e-9 ? 1.5 : 1);
      label(ctx, `${+v.toFixed(2)}${yUnit}`, [x0 - 8, Y(v) + 4], C.muted, 12, 'right');
    }
    for (let s = 0; s <= T + 1e-9; s += tStep) label(ctx, `${s}${tUnit}`, [X(s), y1 + 20], C.muted, 12, 'center');
    return { X, Y };
  }
  function line(ctx, pts, X, Y, color, w, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = w; ctx.setLineDash(dash || []); ctx.lineJoin = 'round'; ctx.beginPath();
    pts.forEach((p, k) => { const x = X(p[0]), y = Y(p[1]); k ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
    ctx.stroke(); ctx.setLineDash([]);
  }
  function band(ctx, X, y0, y1, a, b, color) { ctx.fillStyle = color; ctx.fillRect(X(a), y0, X(b) - X(a), y1 - y0); }

  /* side view of the body at pitch θ (positive = nose down, as in Stage 5).
     World (X right, Z up) -> canvas (cx + X, cy − Z). Body x on screen: (cos θ, sin θ); body z: (sin θ, −cos θ). */
  function body(ctx, cx, cy, th, L) {
    const c = Math.cos(th * D), s = Math.sin(th * D);
    const P = (bx, bz) => [cx + bx * c + bz * s, cy + bx * s - bz * c];
    const h = L * 0.13, w = L / 2;
    ctx.fillStyle = C.accentSoft; ctx.strokeStyle = C.ink; ctx.lineWidth = 2;
    ctx.beginPath(); [P(-w, -h), P(w, -h), P(w, h), P(-w, h)].forEach((p, k) => k ? ctx.lineTo(...p) : ctx.moveTo(...p)); ctx.closePath(); ctx.fill(); ctx.stroke();
    dot(ctx, P(w * 0.82, h * 0.2), 6, C.ink); // the "nose" (front)
    // legs: knee out, foot down along body −z
    [-0.7, 0, 0.7].forEach(f => {
      const hip = P(w * f, -h), knee = P(w * f + (f >= 0 ? 0.12 : -0.12) * L, -h + 0.05 * L), foot = P(w * f + (f >= 0 ? 0.16 : -0.16) * L, -h - 0.32 * L);
      seg(ctx, hip, knee, C.ink, 4); seg(ctx, knee, foot, C.ink, 4);
    });
    return { P, c, s };
  }
  function axes(ctx, P, len) {
    const o = P(0, 0);
    arrow(ctx, o, P(len, 0), C.blue, 2); label(ctx, 'x', P(len + 16, 4), C.blue, 15);
    arrow(ctx, o, P(0, len), C.blue, 2); label(ctx, 'z', P(-6, len + 18), C.blue, 15);
  }
  /* specific force f = (a, 0, g) in the world, drawn from the IMU, split into body x and z */
  function forceSplit(ctx, cx, cy, th, a, k) {
    const c = Math.cos(th * D), s = Math.sin(th * D);
    const fx = a * c - G * s, fz = a * s + G * c;
    const tip = [cx + a * k, cy - G * k];
    const ex = [c, s], ez = [s, -c];
    const px = [cx + fx * k * ex[0], cy + fx * k * ex[1]], pz = [cx + fz * k * ez[0], cy + fz * k * ez[1]];
    seg(ctx, px, tip, C.muted, 1.2, [4, 4]); seg(ctx, pz, tip, C.muted, 1.2, [4, 4]);
    arrow(ctx, [cx, cy], px, C.good, 3); arrow(ctx, [cx, cy], pz, C.good, 3);
    arrow(ctx, [cx, cy], tip, C.accent, 3.5);
    return { fx, fz, px, pz, tip };
  }

  /* ---------- hero: rocking body with the force split ---------- */
  {
    const cv = $('hero8'), ctx = cv.getContext('2d');
    let on = false;
    const t0 = performance.now();
    function draw(now) {
      const W = cv.width, H = cv.height, tt = (now - t0) / 1000;
      const th = Site.reduceMotion ? 12 : 18 * Math.sin(tt * 0.9);
      ctx.clearRect(0, 0, W, H);
      const cx = W / 2 + 40, cy = H * 0.5;
      seg(ctx, [cx, 40], [cx, H - 30], C.line, 1.2, [6, 6]);
      label(ctx, 'world up', [cx + 8, 56], C.muted, 13);
      const { P } = body(ctx, cx, cy, th, 300);
      axes(ctx, P, 70);
      const f = forceSplit(ctx, cx, cy, th, 0, 17);
      label(ctx, 'f', [f.tip[0] + 10, f.tip[1] + 4], C.accent, 18);
      label(ctx, `f_x = ${f.fx.toFixed(2)}`, [24, 40], C.good, 15);
      label(ctx, `f_z = ${f.fz.toFixed(2)}`, [24, 64], C.good, 15);
      label(ctx, `θ = ${fmtDeg(th)}`, [24, 88], C.ink, 15);
      if (on && !Site.reduceMotion) requestAnimationFrame(draw);
    }
    watch(cv, v => { on = v; if (v) requestAnimationFrame(draw); });
    Site.onTheme(() => draw(performance.now()));
    draw(performance.now());
  }

  /* ---------- Step 2: tilt from the accelerometer ---------- */
  {
    const cv = $('tilt'), ctx = cv.getContext('2d'), tp = $('tPitch'), ta = $('tAcc');
    function draw() {
      const th = +tp.value, a = +ta.value, W = cv.width, H = cv.height;
      ctx.clearRect(0, 0, W, H);
      const cx = W / 2, cy = H * 0.52;
      seg(ctx, [40, H - 30], [W - 40, H - 30], C.line, 1.5);
      seg(ctx, [cx, 30], [cx, H - 50], C.line, 1.2, [6, 6]);
      const { P } = body(ctx, cx, cy, th, 330);
      axes(ctx, P, 70);
      const f = forceSplit(ctx, cx, cy, th, a, 19);
      label(ctx, 'f', [f.tip[0] + 10, f.tip[1] + 4], C.accent, 18);
      label(ctx, 'f_x', [f.px[0] + (f.fx >= 0 ? 8 : -36), f.px[1] + 22], C.good, 14);
      label(ctx, 'f_z', [f.pz[0] + 10, f.pz[1]], C.good, 14);
      if (Math.abs(a) > 0.05) {
        arrow(ctx, [cx, 40], [cx + a * 40, 40], C.bad, 3);
        label(ctx, `a = ${a.toFixed(1)} m/s²`, [cx + a * 40 + (a > 0 ? 10 : -10), 45], C.bad, 13, a > 0 ? 'left' : 'right');
      }
      const est = Math.atan2(-f.fx, Math.abs(f.fz)) / D;
      Site.kv($('tiltKv'), [
        [t('k_fx'), `${f.fx.toFixed(2)} m/s²`], [t('k_fz'), `${f.fz.toFixed(2)} m/s²`],
        [t('k_true'), fmtDeg(th)], [t('k_est'), fmtDeg(est)], [t('k_errp'), fmtDeg(est - th)],
      ]);
    }
    Site.slider(tp, v => `${v}°`, draw); Site.slider(ta, v => `${v.toFixed(1)}`, draw);
    Site.onLang(draw); Site.onTheme(draw);
  }

  /* ---------- Step 3: integrating the gyro ---------- */
  {
    const cv = $('gyro'), ctx = cv.getContext('2d'), gb = $('gBias'), gc = $('gCreep');
    let mode = 'zupt';
    const T = 300, N = Math.round(T / DT);
    /* each 75 s: still 10 s, turn 90° in 15 s, walk straight 50 s */
    const phase = s => { const r = s % 75; return r < 10 ? 'still' : r < 25 ? 'turn' : 'walk'; };
    function run(bias0, creep, m) {
      const R = rng(7), pts = [], truth = [];
      let psi = 0, est = 0, bhat = 0, sum = 0, cnt = 0, first = true;
      for (let k = 0; k < N; k++) {
        const s = k * DT, ph = phase(s), rate = ph === 'turn' ? 6 : 0;
        const w = rate + bias0 + creep * s / 60 + 0.09 * R.n();
        if (ph === 'still') {
          sum += w; cnt++;
          if (cnt >= 50 && (m === 'zupt' || (m === 'once' && first))) bhat = sum / cnt;
        } else { if (cnt) first = false; sum = 0; cnt = 0; }
        psi += rate * DT;
        est += (w - (m === 'raw' ? 0 : bhat)) * DT;
        if (k % 25 === 0 || k === N - 1) { pts.push([s, est]); truth.push([s, psi]); }
      }
      return { pts, truth, err: est - psi };
    }
    function draw() {
      const b0 = +gb.value, cr = +gc.value, W = cv.width, H = cv.height;
      const res = { raw: run(b0, cr, 'raw'), once: run(b0, cr, 'once'), zupt: run(b0, cr, 'zupt') }, r = res[mode];
      ctx.clearRect(0, 0, W, H);
      let ymax = 400; r.pts.forEach(p => { ymax = Math.max(ymax, p[1] + 20); });
      ymax = Math.ceil(ymax / 100) * 100;
      const box = { x0: 80, x1: W - 30, y0: 20, y1: H - 40 };
      for (let s = 0; s < T; s += 75) band(ctx, x => box.x0 + x / T * (box.x1 - box.x0), box.y0, box.y1, s, s + 10, C.blueSoft);
      const { X, Y } = frame(ctx, { ...box, T, ymin: -50, ymax, yStep: ymax > 600 ? 200 : 100, tStep: 60 });
      line(ctx, r.truth, X, Y, C.ink, 2.5);
      line(ctx, r.pts, X, Y, C.accent, 2.5);
      $('gyroKv').innerHTML = [tile(t('k_after'), fmtDeg(r.err)),
        ...['raw', 'once', 'zupt'].filter(k => k !== mode).map(k => tile(t(k === 'raw' ? 'bRaw' : k === 'once' ? 'bOnce' : 'bZupt'), fmtDeg(res[k].err)))].join('');
    }
    pressSeg($('gyroSeg'), 'm', m => { mode = m; draw(); });
    Site.slider(gb, v => `${v.toFixed(2)} °/s`, draw); Site.slider(gc, v => `${v.toFixed(3)}`, draw);
    Site.onLang(draw); Site.onTheme(draw);
  }

  /* ---------- Step 4: complementary filter ---------- */
  {
    const cv = $('comp'), ctx = cv.getContext('2d'), ca = $('cAlpha'), cs = $('cShake');
    const T = 12, N = Math.round(T / DT);
    const truth = k => { const s = k * DT; return 8 * Math.min(1, Math.max(0, s - 4)); };
    function draw() {
      const al = +ca.value, sh = +cs.value, W = cv.width, H = cv.height, R = rng(3);
      const pT = [], pA = [], pG = [], pF = [];
      let gyroOnly = 0, est = 0, se = 0, sa = 0;
      for (let k = 0; k < N; k++) {
        const s = k * DT, th = truth(k), rate = (truth(k + 1) - th) / DT;
        const shake = sh * (Math.sin(2 * Math.PI * 1.6 * s) + 0.5 * Math.sin(2 * Math.PI * 4.1 * s + 1) + 0.3 * R.n());
        const acc = th + Math.atan(shake / G) / D;
        const w = rate + 0.5 + 0.09 * R.n();
        gyroOnly += w * DT;
        est = k ? al * (est + w * DT) + (1 - al) * acc : acc;
        se += (est - th) ** 2; sa += (acc - th) ** 2;
        pT.push([s, th]); pA.push([s, acc]); pG.push([s, gyroOnly]); pF.push([s, est]);
      }
      ctx.clearRect(0, 0, W, H);
      const { X, Y } = frame(ctx, { x0: 70, x1: W - 30, y0: 20, y1: H - 40, T, ymin: -6, ymax: 16, yStep: 4, tStep: 2 });
      const cl = p => [p[0], Math.max(-6, Math.min(16, p[1]))];
      line(ctx, pA.map(cl), X, Y, C.muted, 1.2);
      line(ctx, pG.map(cl), X, Y, C.blue, 2);
      line(ctx, pT, X, Y, C.ink, 2.5);
      line(ctx, pF, X, Y, C.accent, 3);
      const tau = al < 1 ? al * DT / (1 - al) : Infinity;
      $('compKv').innerHTML = [tile(t('k_rms'), `${Math.sqrt(se / N).toFixed(2)}°`), tile(t('k_tau'), `${tau.toFixed(2)} s`), tile(t('k_accrms'), `${Math.sqrt(sa / N).toFixed(2)}°`)].join('');
    }
    Site.slider(ca, v => v.toFixed(3), draw); Site.slider(cs, v => `${v.toFixed(1)}`, draw);
    Site.onLang(draw); Site.onTheme(draw);
  }

  /* ---------- Step 5: leveling with a proportional step and 3 frames of delay ---------- */
  {
    const cv = $('level'), ctx = cv.getContext('2d'), lb = $('lBoard'), lk = $('lK');
    const T = 6, N = Math.round(T / DT), DELAY = 3;
    function draw() {
      const B = +lb.value, K = +lk.value, W = cv.width, H = cv.height, R = rng(11);
      const hist = [], pW = [], pM = [];
      let cmd = 0;
      for (let k = 0; k < N; k++) {
        const s = k * DT, board = B * Math.min(1, Math.max(0, (s - 1) / 0.3));
        const world = board + cmd;
        hist.push(world);
        const m = (hist[k - DELAY] ?? 0) + 0.05 * R.n();
        cmd -= K * m;
        cmd = Math.max(-30, Math.min(30, cmd)); // body_ik cannot tilt further
        pW.push([s, world]); pM.push([s, m]);
      }
      ctx.clearRect(0, 0, W, H);
      const lim = Math.max(10, Math.abs(B) + 4);
      const clip = p => [p[0], Math.max(-lim, Math.min(lim, p[1]))];
      const { X, Y } = frame(ctx, { x0: 70, x1: W - 30, y0: 20, y1: H - 40, T, ymin: -lim, ymax: lim, yStep: lim > 12 ? 8 : 4, tStep: 1 });
      ctx.fillStyle = C.grid; ctx.fillRect(X(0), Y(1), X(T) - X(0), Y(-1) - Y(1));
      seg(ctx, [X(1), 20], [X(1), H - 40], C.muted, 1, [3, 4]);
      line(ctx, pM.map(clip), X, Y, C.blue, 1.5);
      line(ctx, pW.map(clip), X, Y, C.accent, 3);
      let last = -1; pW.forEach((p, k) => { if (Math.abs(p[1]) > 1) last = k; });
      const settle = last < 0 ? 0 : last === N - 1 ? null : (last + 1) * DT - 1;
      const sg = Math.sign(B) || 1;
      let over = 0; pW.forEach(p => { if (p[0] > 1) over = Math.max(over, -sg * p[1]); });
      $('levelKv').innerHTML = [tile(t('k_settle'), settle == null ? '—' : `${Math.max(0, settle).toFixed(2)} s`), tile(t('k_over'), `${over.toFixed(1)}°`), tile(t('k_final'), fmtDeg(pW[N - 1][1]))].join('');
    }
    Site.slider(lb, v => `${v}°`, draw); Site.slider(lk, v => v.toFixed(2), draw);
    Site.onLang(draw); Site.onTheme(draw);
  }

  /* ---------- Step 6: detecting a touch from total current ---------- */
  {
    const cv = $('probe'), ctx = cv.getContext('2d'), pt = $('pThr'), pc = $('pConf');
    const N = 150, NB = 10;
    let mode = 'still', seed = 5;
    /* one probe: total current in mA, frame of touch */
    function trial(sd, m) {
      const R = rng(sd), touch = 70 + Math.floor(R.u() * 40), ph = R.u() * 6.28, I = [];
      for (let k = 0; k < N; k++) {
        let v = 1200 + (m === 'still' ? 15 * R.n() : 300 * Math.sin(2 * Math.PI * 1.2 * k * DT + ph) + 40 * R.n());
        if (k >= touch) v += 15 * (k - touch);
        I.push(v);
      }
      return { I, touch };
    }
    function detect(I, thr, conf) {
      let base = 0; for (let k = 0; k < NB; k++) base += I[k]; base /= NB;
      let run = 0;
      for (let k = NB; k < I.length; k++) { run = I[k] > base + thr ? run + 1 : 0; if (run >= conf) return { k, base }; }
      return { k: null, base };
    }
    function draw() {
      const thr = +pt.value, conf = +pc.value, W = cv.width, H = cv.height;
      const tr = trial(seed, mode), d = detect(tr.I, thr, conf);
      ctx.clearRect(0, 0, W, H);
      const { X, Y } = frame(ctx, { x0: 80, x1: W - 30, y0: 20, y1: H - 40, T: N * DT, ymin: 700, ymax: 2700, yStep: 500, tStep: 0.5, yUnit: '' });
      label(ctx, 'mA', [80, 14], C.muted, 12, 'right');
      band(ctx, X, 20, H - 40, 0, NB * DT, C.grid);
      seg(ctx, [X(0), Y(d.base + thr)], [X(N * DT), Y(d.base + thr)], C.ink, 1.5, [8, 5]);
      seg(ctx, [X(tr.touch * DT), 20], [X(tr.touch * DT), H - 40], C.muted, 1.5, [2, 4]);
      line(ctx, tr.I.map((v, k) => [k * DT, Math.min(2700, v)]), X, Y, C.accent, 2);
      let kvs;
      if (d.k != null) {
        const ok = d.k >= tr.touch, x = X(d.k * DT), y = Y(Math.min(2700, tr.I[d.k]));
        seg(ctx, [x, 20], [x, H - 40], ok ? C.good : C.bad, 2.5);
        dot(ctx, [x, y], 7, ok ? C.good : C.bad);
        kvs = [tile(t('k_det'), `${(d.k * DT).toFixed(2)} s`), tile(t('k_late'), ok ? `${((d.k - tr.touch) * DT * 1000).toFixed(0)} ms` : '✗')];
      } else kvs = [tile(t('k_det'), '—'), tile(t('k_late'), '—')];
      let fa = 0, miss = 0;
      for (let s = 1000; s < 1100; s++) {
        const r = trial(s, mode), q = detect(r.I, thr, conf);
        if (q.k == null) miss++; else if (q.k < r.touch) fa++;
      }
      $('probeKv').innerHTML = kvs.concat([tile(t('k_fa'), fa), tile(t('k_miss'), miss)]).join('');
    }
    pressSeg($('probeSeg'), 'm', m => { mode = m; draw(); });
    $('pNew').addEventListener('click', () => { seed = (seed * 7 + 13) % 997; draw(); });
    Site.slider(pt, v => `${v} mA`, draw); Site.slider(pc, v => `${v}`, draw);
    Site.onLang(draw); Site.onTheme(draw);
  }
})();
