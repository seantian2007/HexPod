/* Stage 7 widgets: hero timeline, delay vs alarm clock, float32 clock drift, scheduler, deadman timer. */
(() => {
  const $ = id => document.getElementById(id);
  const C = Site.C, t = Site.t, { seg, dot, label } = Site.cv;
  const tile = (k, v) => `<div><span class="k">${k}</span>${v}</div>`;
  const watch = (el, fn) => new IntersectionObserver(es => es.forEach(e => fn(e.isIntersecting))).observe(el);
  const pressSeg = (box, attr, fn) => box.querySelectorAll('button').forEach(b => b.addEventListener('click', () => {
    box.querySelectorAll('button').forEach(x => x.setAttribute('aria-pressed', x === b));
    fn(b.dataset[attr]);
  }));
  function hatch(ctx, x, y, w, h, color) {
    ctx.save(); ctx.beginPath(); ctx.rect(x, y, w, h); ctx.clip();
    ctx.strokeStyle = color; ctx.lineWidth = 1.5;
    for (let k = -h; k < w; k += 7) { ctx.beginPath(); ctx.moveTo(x + k, y + h); ctx.lineTo(x + k + h, y); ctx.stroke(); }
    ctx.restore(); ctx.strokeStyle = color; ctx.lineWidth = 1; ctx.strokeRect(x + 0.5, y + 0.5, w - 1, h - 1);
  }
  function box(ctx, x, y, w, h, fill) { ctx.fillStyle = fill; ctx.fillRect(x, y, Math.max(1, w), h); }

  /* ---- one-core scheduler simulation (0.1 ms steps), shared by the hero and Step 5 ----
     control: period 20 ms, `work` ms per frame; comm: jobs [{at, dur}]; prio: control above comm or not;
     spin: control busy-waits between frames instead of sleeping (it is never Blocked). */
  function simulate({ T = 100, work = 3, jobs = [], ctlHigh = true, spin = false }) {
    const dt = 0.1, segs = [], waits = { ctl: [], comm: [] }, starts = [];
    let ctlLeft = 0, nextRel = 0, frameStarted = true, jobsLeft = jobs.map(j => ({ ...j, left: j.dur })), commCpu = 0, idle = 0;
    const push = (arr, who, t0, kind) => {
      const last = arr[arr.length - 1];
      if (last && last.who === who && last.kind === kind && Math.abs(last.t1 - t0) < 1e-6) last.t1 = t0 + dt;
      else arr.push({ who, kind, t0, t1: t0 + dt });
    };
    for (let k = 0; k < Math.round(T / dt); k++) {
      const now = k * dt + 1e-9;
      if (now >= nextRel) { ctlLeft = work; nextRel += 20; frameStarted = false; }
      const job = jobsLeft.find(j => j.at <= now && j.left > 1e-9);
      const ctlReady = ctlLeft > 1e-9 || spin, commReady = !!job;
      let run = 'idle';
      if (ctlReady && commReady) run = ctlHigh ? 'ctl' : 'comm';
      else if (ctlReady) run = 'ctl'; else if (commReady) run = 'comm';
      if (run === 'ctl') {
        if (ctlLeft > 1e-9) {
          if (!frameStarted) { starts.push(now - (nextRel - 20)); frameStarted = true; }
          ctlLeft -= dt; push(segs, 'ctl', k * dt, 'work');
        } else push(segs, 'ctl', k * dt, 'spin');
        if (commReady) push(waits.comm, 'comm', k * dt, 'wait');
      } else if (run === 'comm') {
        job.left -= dt; commCpu += dt; push(segs, 'comm', k * dt, 'work');
        if (ctlLeft > 1e-9) push(waits.ctl, 'ctl', k * dt, 'wait');
      } else { idle += dt; push(segs, 'idle', k * dt, 'idle'); }
    }
    return { segs, waits, starts, commCpu, idle, commNeed: jobs.reduce((s, j) => s + j.dur, 0) };
  }

  function drawTimeline(ctx, W, sim, { T, x0, y0, rowH, gap, names, cursor }) {
    const sx = (W - x0 - 20) / T, rows = { ctl: 0, comm: 1, idle: 2 };
    const ry = r => y0 + r * (rowH + gap);
    ['ctl', 'comm', 'idle'].forEach(k => {
      ctx.fillStyle = C.grid; ctx.fillRect(x0, ry(rows[k]), W - x0 - 20, rowH);
      label(ctx, names[k], [x0 - 10, ry(rows[k]) + rowH / 2 + 5], C.ink, 14, 'right');
    });
    const lim = cursor == null ? T : cursor;
    const clip = s => [Math.max(0, s.t0), Math.min(lim, s.t1)];
    sim.waits.ctl.concat(sim.waits.comm).forEach(s => {
      const [a, b] = clip(s); if (b <= a) return;
      hatch(ctx, x0 + a * sx, ry(rows[s.who]) + 4, (b - a) * sx, rowH - 8, s.who === 'ctl' ? C.accent : C.blue);
    });
    sim.segs.forEach(s => {
      const [a, b] = clip(s); if (b <= a) return;
      const col = s.who === 'ctl' ? C.accent : s.who === 'comm' ? C.blue : C.line;
      ctx.globalAlpha = s.kind === 'spin' ? 0.35 : 1;
      box(ctx, x0 + a * sx, ry(rows[s.who]), (b - a) * sx, rowH, col);
      ctx.globalAlpha = 1;
    });
    for (let m = 0; m <= T; m += 20) {
      const x = x0 + m * sx;
      seg(ctx, [x, y0 - 10], [x, ry(2) + rowH + 6], C.muted, 1, [4, 4]);
      label(ctx, `${m} ms`, [x, ry(2) + rowH + 24], C.muted, 12, 'center');
    }
    if (cursor != null) seg(ctx, [x0 + cursor * sx, y0 - 14], [x0 + cursor * sx, ry(2) + rowH + 8], C.ink, 2);
  }

  /* ---------- hero: animated timeline ---------- */
  {
    const cv = $('heroTl'), ctx = cv.getContext('2d');
    const T = 100, sim = simulate({ T, work: 3, jobs: [{ at: 5, dur: 9 }, { at: 27, dur: 4 }, { at: 46, dur: 13 }, { at: 71, dur: 6 }, { at: 88, dur: 3 }] });
    let on = false, t0 = performance.now();
    function draw(now) {
      const W = cv.width, H = cv.height;
      ctx.clearRect(0, 0, W, H);
      const cur = Site.reduceMotion ? T : ((now - t0) / 40) % (T + 15);
      label(ctx, 'core 1', [20, 40], C.muted, 14);
      drawTimeline(ctx, W, sim, { T, x0: 92, y0: 80, rowH: 64, gap: 26, names: { ctl: 'control', comm: 'comm', idle: 'idle' }, cursor: Math.min(cur, T) });
      if (on && !Site.reduceMotion) requestAnimationFrame(draw);
    }
    watch(cv, v => { on = v; if (v) requestAnimationFrame(draw); });
    Site.onTheme(() => draw(performance.now()));
    draw(performance.now());
  }

  /* ---------- Step 2: delay vs alarm clock ---------- */
  {
    const cv = $('wait'), ctx = cv.getContext('2d'), wk = $('wWork'), hc = $('wHic');
    let mode = 'a';
    const HIC_FRAME = 6, N = 45;
    function starts(work, hic, m) {
      const s = [0];
      for (let k = 1; k < N; k++) {
        const prevWork = work + (k - 1 === HIC_FRAME ? hic : 0);
        s.push(m === 'a' ? s[k - 1] + prevWork + 20 : Math.max(k * 20, s[k - 1] + prevWork));
      }
      return s;
    }
    function draw() {
      const W = cv.width, H = cv.height, work = +wk.value, hic = +hc.value, s = starts(work, hic, mode);
      ctx.clearRect(0, 0, W, H);
      const x0 = 120, Tshow = 560, sx = (W - x0 - 30) / Tshow, yP = 90, yA = 200;
      label(ctx, t('k_plan'), [x0 - 14, yP + 5], C.ink, 14, 'right');
      label(ctx, t('k_actual'), [x0 - 14, yA + 20], C.ink, 14, 'right');
      seg(ctx, [x0, yP], [W - 30, yP], C.line, 1.5);
      for (let m = 0; m <= Tshow; m += 20) {
        const x = x0 + m * sx;
        seg(ctx, [x, yP - 10], [x, yP + 10], C.muted, 1.5);
        if (m % 100 === 0) label(ctx, `${m} ms`, [x, yP - 20], C.muted, 12, 'center');
      }
      seg(ctx, [x0, yA + 44], [W - 30, yA + 44], C.line, 1.5);
      for (let k = 0; k < N; k++) {
        if (s[k] > Tshow) break;
        const x = x0 + s[k] * sx, w = (work + (k === HIC_FRAME ? hic : 0)) * sx;
        const late = s[k] - k * 20;
        if (k * 20 <= Tshow) seg(ctx, [x0 + k * 20 * sx, yP + 10], [x, yA], late > 0.05 ? C.bad : C.good, 1.2, [3, 3]);
        box(ctx, x, yA, Math.min(w, W - 30 - x), 40, k === HIC_FRAME && hic > 0 ? C.bad : C.accent);
        dot(ctx, [x, yA], 3.5, C.ink);
      }
      const rate = mode === 'a' ? 1000 / (20 + work) : 50;
      let worst = 0; s.forEach((v, k) => { worst = Math.max(worst, v - k * 20); });
      label(ctx, mode === 'a' ? 'A · delay(20)' : 'B · next += 20 ms', [x0, 300], C.ink, 15);
      $('waitKv').innerHTML = [tile(t('k_rate'), `${rate.toFixed(1)} Hz`), tile(t('k_late'), `${(s[40] - 800).toFixed(1)} ms`), tile(t('k_max'), `${worst.toFixed(1)} ms`)].join('');
    }
    pressSeg($('waitSeg'), 'm', m => { mode = m; draw(); });
    Site.slider(wk, v => `${v} ms`, draw); Site.slider(hc, v => `${v} ms`, draw);
    Site.onLang(draw); Site.onTheme(draw); draw();
  }

  /* ---------- Step 4: float32 clock ---------- */
  {
    const cv = $('f32'), ctx = cv.getContext('2d'), mn = $('fMin');
    const f = Math.fround, DT = f(0.02);
    const ulp = x => (x <= 0 ? 0 : Math.pow(2, Math.floor(Math.log2(x)) - 23));
    let cache = null;
    function run(minutes) {
      const n = Math.round(minutes * 3000), every = Math.max(1, Math.floor(n / 600)), pts = [];
      let tf = f(0);
      for (let k = 1; k <= n; k++) {
        tf = f(tf + DT);
        if (k % every === 0 || k === n) pts.push([k * 0.02, tf - k * 0.02]);
      }
      return { pts, end: pts[pts.length - 1], n, tEnd: tf };
    }
    function draw() {
      const minutes = +mn.value;
      if (!cache || cache.m !== minutes) cache = { m: minutes, r: run(minutes) };
      const { pts, end, n, tEnd } = cache.r, W = cv.width, H = cv.height;
      ctx.clearRect(0, 0, W, H);
      const x0 = 90, x1 = W - 90, y0 = 30, y1 = H - 50, Tm = minutes * 60;
      let emax = 1e-3; pts.forEach(p => { emax = Math.max(emax, Math.abs(p[1])); });
      const sy = (y1 - y0) / 2 / emax, ym = (y0 + y1) / 2, X = s => x0 + s / Tm * (x1 - x0);
      seg(ctx, [x0, ym], [x1, ym], C.line, 1.2); seg(ctx, [x0, y0], [x0, y1], C.line, 1.2); seg(ctx, [x1, y0], [x1, y1], C.line, 1.2);
      label(ctx, `+${emax.toPrecision(2)} s`, [x0 - 8, y0 + 5], C.accent, 12, 'right');
      label(ctx, `−${emax.toPrecision(2)} s`, [x0 - 8, y1 + 5], C.accent, 12, 'right');
      label(ctx, '0', [x0 - 8, ym + 5], C.accent, 12, 'right');
      for (let k = 0; k <= 4; k++) label(ctx, `${(minutes * k / 4).toFixed(minutes < 8 ? 1 : 0)} min`, [X(Tm * k / 4), y1 + 24], C.muted, 12, 'center');
      // spacing of floats (right axis), as a fraction of dt
      const uMax = ulp(Tm) / 0.02;
      ctx.strokeStyle = C.blue; ctx.lineWidth = 2; ctx.beginPath();
      for (let k = 0; k <= 300; k++) {
        const s = Tm * k / 300, u = ulp(s) / 0.02, y = y1 - (u / uMax) * (y1 - y0);
        k ? ctx.lineTo(X(s), y) : ctx.moveTo(X(s), y);
      }
      ctx.stroke();
      label(ctx, `${(uMax * 100).toPrecision(2)}% of dt`, [x1 + 8, y0 + 5], C.blue, 12);
      ctx.strokeStyle = C.accent; ctx.lineWidth = 2.5; ctx.beginPath();
      pts.forEach((p, k) => { const x = X(p[0]), y = ym - p[1] * sy; k ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
      ctx.stroke();
      $('f32Kv').innerHTML = [tile(t('k_frames'), n.toLocaleString('en')), tile(t('k_err'), `${end[1] >= 0 ? '+' : '−'}${Math.abs(end[1]).toFixed(3)} s`),
        tile(t('k_ulp'), `${(ulp(tEnd) * 1000).toPrecision(2)} ms`)].join('');
    }
    Site.slider(mn, v => `${v} min`, draw);
    Site.onLang(draw); Site.onTheme(draw);
  }

  /* ---------- Step 5: scheduler ---------- */
  {
    const cv = $('sched'), ctx = cv.getContext('2d'), bs = $('sBusy');
    let ctlHigh = true, spin = false;
    function draw() {
      const busy = +bs.value, T = 100;
      const sim = simulate({ T, work: 3, jobs: [{ at: 5, dur: busy }, { at: 66, dur: 4 }], ctlHigh, spin });
      const W = cv.width;
      ctx.clearRect(0, 0, W, cv.height);
      drawTimeline(ctx, W, sim, { T, x0: 150, y0: 40, rowH: 64, gap: 30, names: { ctl: t('k_rowCtl'), comm: t('k_rowComm'), idle: 'idle' } });
      const jit = sim.starts.length ? Math.max(...sim.starts) : 0;
      $('schKv').innerHTML = [tile(t('k_cjit'), `${jit.toFixed(1)} ms`), tile(t('k_comm'), `${sim.commCpu.toFixed(1)} / ${sim.commNeed.toFixed(0)} ms`), tile(t('k_idle'), `${sim.idle.toFixed(1)} ms`)].join('');
    }
    pressSeg($('schPri'), 'p', p => { ctlHigh = p === 'hi'; draw(); });
    pressSeg($('schWait'), 'w', w => { spin = w === 'spin'; draw(); });
    Site.slider(bs, v => `${v} ms`, draw);
    Site.onLang(draw); Site.onTheme(draw);
  }

  /* ---------- Step 7: deadman timer ---------- */
  {
    const cv = $('dead'), ctx = cv.getContext('2d'), loss = $('dLoss'), thr = $('dThr'), plug = $('dPlug');
    let seed = 7;
    const rnd = () => ((seed = (seed * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff);
    // offline statistics: 10 minutes at the chosen loss rate
    function stats(p, th) {
      let s = 99, last = 0, falses = 0, gap = 0, stopped = false;
      for (let now = 10; now <= 600000; now += 10) {
        if (now % 50 === 0) {
          s = (s * 1103515245 + 12345) & 0x7fffffff;
          if (s / 0x7fffffff >= p) { gap = Math.max(gap, now - last); last = now; stopped = false; }
        }
        if (!stopped && now - last > th) { falses++; stopped = true; }
      }
      return { perMin: falses / 10, gap };
    }
    const WIN = 10000;                     // ms shown
    let simT = 0, lastRx = 0, nextTx = 50, hist = [], stops = [], walking = true, unplugAt = null, reactMs = null, on = false, prev = null;
    function reset() { simT = 0; lastRx = 0; nextTx = 50; hist = []; stops = []; walking = true; unplugAt = null; reactMs = null; seed = 7; plug.setAttribute('aria-pressed', 'false'); plug.textContent = t('bUnplug'); }
    function step(ms) {
      const p = +loss.value / 100, th = +thr.value;
      for (let k = 0; k < ms; k += 5) {
        simT += 5;
        if (simT >= nextTx) {
          nextTx += 50;
          if (unplugAt == null && rnd() >= p) { lastRx = simT; if (!walking) walking = true; }
        }
        const age = simT - lastRx;
        if (walking && age > th) { walking = false; stops.push({ t: simT, real: unplugAt != null }); if (unplugAt != null && reactMs == null) reactMs = simT - unplugAt; }
        if (simT % 10 === 0) hist.push([simT, age]);
      }
      while (hist.length && hist[0][0] < simT - WIN) hist.shift();
      while (stops.length && stops[0].t < simT - WIN) stops.shift();
    }
    function draw() {
      const W = cv.width, H = cv.height, th = +thr.value;
      ctx.clearRect(0, 0, W, H);
      const x0 = 80, x1 = W - 30, y0 = 40, y1 = H - 60, ymax = 1200;
      const X = tt => x1 - (simT - tt) / WIN * (x1 - x0), Y = v => y1 - Math.min(v, ymax) / ymax * (y1 - y0);
      seg(ctx, [x0, y1], [x1, y1], C.line, 1.2);
      [0, 300, 600, 900, 1200].forEach(v => label(ctx, `${v} ms`, [x0 - 8, Y(v) + 4], C.muted, 12, 'right'));
      seg(ctx, [x0, Y(th)], [x1, Y(th)], C.bad, 2, [7, 5]);
      label(ctx, `${t('lThr')} ${th} ms`, [x0 + 8, Y(th) - 8], C.bad, 13);
      ctx.strokeStyle = C.blue; ctx.lineWidth = 2; ctx.beginPath();
      hist.forEach((h, k) => { const x = X(h[0]), y = Y(h[1]); k ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
      ctx.stroke();
      stops.forEach(s => { const x = X(s.t); seg(ctx, [x, y0], [x, y1], C.bad, s.real ? 3 : 2); label(ctx, s.real ? '■ STOP' : '✗', [x + 4, y0 + 12], C.bad, 13); });
      if (unplugAt != null && unplugAt > simT - WIN) { const x = X(unplugAt); seg(ctx, [x, y0 - 14], [x, y1], C.ink, 2); label(ctx, '🔌', [x - 8, y0 - 18], C.ink, 16); }
      label(ctx, walking ? '● WALKING' : '■ SETTLED', [x1, 24], walking ? C.good : C.bad, 15, 'right');
      for (let s = 0; s <= 10; s += 2) label(ctx, `−${10 - s} s`, [x0 + s / 10 * (x1 - x0), y1 + 24], C.muted, 12, 'center');
      const st = stats(+loss.value / 100, th);
      $('deadKv').innerHTML = [tile(t('k_false'), st.perMin.toFixed(1)), tile(t('k_gap'), `${st.gap} ms`), tile(t('k_react'), reactMs == null ? '—' : `${reactMs} ms`)].join('');
    }
    function frame(now) {
      if (!on) { prev = null; return; }
      const d = prev == null ? 16 : Math.min(100, now - prev); prev = now;
      if (!Site.reduceMotion) step(Math.round(d / 5) * 5 || 5);
      draw();
      requestAnimationFrame(frame);
    }
    plug.addEventListener('click', () => {
      if (unplugAt == null) { unplugAt = simT; reactMs = null; plug.setAttribute('aria-pressed', 'true'); plug.textContent = t('bReplug'); }
      else { unplugAt = null; plug.setAttribute('aria-pressed', 'false'); plug.textContent = t('bUnplug'); }
      if (Site.reduceMotion) { step(1500); draw(); }
    });
    Site.slider(loss, v => `${v}%`, () => draw());
    Site.slider(thr, v => `${v} ms`, () => draw());
    reset(); step(WIN);
    watch(cv, v => { on = v; if (v) requestAnimationFrame(frame); });
    Site.onLang(() => { plug.textContent = t(unplugAt == null ? 'bUnplug' : 'bReplug'); draw(); });
    Site.onTheme(draw); draw();
  }
})();
