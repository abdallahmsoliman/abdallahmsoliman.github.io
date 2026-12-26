// The projects draw themselves, in the style of the reports, and the visitor can play with them.
// Every drawing is a small simulation with the same steps and numbers as the firmware or the MATLAB files.
// All drawings use a sheet of 1200 x 620, like src/lab.js.
(() => {
  const TAU = 6.2831853, DEG = 180 / Math.PI, clamp = (v, a, b) => Math.max(a, Math.min(b, v)), gauss = () => Math.sqrt(-2 * Math.log(1 - Math.random())) * Math.cos(TAU * Math.random());
  const C = { ink: "#f4f4f2", bone: "#d9d9d6", mid: "#8b8b93", dim: "#4a4a52", dark: "#2a2a30", hot: "#ff7a59", sun: "#ffb03a", sky: "#7cd0ec", leaf: "#8ad9ad", bg: "#141416" };
  // Drawing helpers
  const pen = (x) => ({
    line(p, color, width = 5, dash = []) { x.strokeStyle = color; x.lineWidth = width; x.lineCap = x.lineJoin = "round"; x.setLineDash(dash); x.beginPath(); p.forEach((q) => x.lineTo(q[0], q[1])); x.stroke(); x.setLineDash([]); },
    disc(cx, cy, r, fill, edge = C.bg, width = 5) { x.beginPath(); x.arc(cx, cy, r, 0, TAU); x.fillStyle = fill; x.fill(); if (width) { x.strokeStyle = edge; x.lineWidth = width; x.stroke(); } },
    ring(cx, cy, r, color, width = 10) { x.beginPath(); x.arc(cx, cy, r, 0, TAU); x.strokeStyle = color; x.lineWidth = width; x.stroke(); },
    box(a, b, w, h, fill, r = 8) { x.beginPath(); x.roundRect(a, b, w, h, r); x.fillStyle = fill; x.fill(); },
    shape(p, fill) { x.beginPath(); p.forEach((q) => x.lineTo(q[0], q[1])); x.closePath(); x.fillStyle = fill; x.fill(); },
    text(s, a, b, size, fill, align = "center") { x.fillStyle = fill; x.direction = "ltr"; x.textAlign = align; x.font = `700 ${size}px Archivo, "Segoe UI", sans-serif`; x.fillText(s, a, b); },
    at(a, b, turn, fn) { x.save(); x.translate(a, b); x.rotate(turn); fn(); x.restore(); },
    wheel(cx, cy, r, turn, mark = C.hot) { this.disc(cx, cy, r, C.dark, C.bone, r * .14); this.at(cx, cy, turn, () => { for (let i = 0; i < 6; i++) { x.rotate(TAU / 6); this.line([[0, r * .2], [0, r * .82]], i ? C.mid : mark, r * .1); } }); this.disc(cx, cy, r * .2, mark, C.bg, 4); },
  });
  // A curve that rolls to the left, with a quiet line in the middle.
  function roll(lines, lo, hi, keep = 300) {
    const data = [], push = (p) => { data.push(p); if (data.length > keep) data.shift(); };
    push.draw = (d, a, b, w, h, zero = 0) => { const y = (v) => b + h - h * (clamp(v, lo, hi) - lo) / (hi - lo); d.line([[a, y(zero)], [a + w, y(zero)]], C.dim, 3); lines.forEach(([color, width, dash], k) => { if (data.length > 1) d.line(data.map((p, i) => [a + w * i / (keep - 1), y(p[k])]), color, width, dash); }); };
    return push;
  }

  const PLAY = {
    // The same steps as balance.c, against the robot model of sim.cpp.
    "balancing-robot"() {
      const P = { mb: .8526, lc: .04829, Ib: 3.0094e-3, mw: .0352, Iw: 2.4016e-5, rw: .0325, Rm: 2.8993, Ke: .32997, Kt: .29886, Jm: 1.79408e-3, bm: 1.99622e-3, Tc: .0299 }, DT = .005, plot = roll([[C.hot, 8]], -20, 20);
      let s, k, c, left = 0, cmd = 0, push = 0, pushT = 0, next = 0, count = 0, n = 0, hit = 0; const counts = () => Math.floor((s.x / P.rw - s.th) * 1320 / TAU);
      const reset = () => { s = { x: s?.x ?? 0, v: 0, th: .05, w: 0, ax: 0, aw: 0, volts: 0 }; k = null; c = { on: true, wheel: -s.th, rate: 0, posRef: 0, velRef: 0 }; left = 0; count = counts(); }; reset();
      function control(af, au, gyro, dc) {
        const acc = Math.atan2(-af, au); k ??= { a: acc, b: 0, p: [.1, 0, 0, .01] }; const p = k.p, dev = Math.abs(Math.hypot(af, au) - 9.80665) / 9.80665, r = .5 * (1 + 200 * dev * dev);
        k.a += DT * (gyro - k.b); p[0] += DT * (DT * p[3] - p[1] - p[2]) + 2e-5; p[1] -= DT * p[3]; p[2] -= DT * p[3]; p[3] += 1e-7;
        const q = p[0] + r, k0 = p[0] / q, k1 = p[2] / q, e = acc - k.a, p0 = p[0], p1 = p[1]; k.a += k0 * e; k.b += k1 * e; p[0] -= k0 * p0; p[1] -= k0 * p1; p[2] -= k1 * p0; p[3] -= k1 * p1;
        const rate = gyro - k.b, d = dc * TAU / 1320; c.wheel += d; c.rate += .35 * (d / DT - c.rate); const pos = P.rw * (c.wheel + k.a), vel = P.rw * (c.rate + rate);
        if (Math.abs(k.a) > .7) c.on = false; if (!c.on) return 0;
        c.velRef += clamp(cmd - c.velRef, -1.5 * DT, 1.5 * DT); c.posRef += c.velRef * DT; const er = clamp(pos - c.posRef, -.25, .25); c.posRef = pos - er;
        let u = -(-42.0833 * er - 58.1821 * (vel - c.velRef) - 109.0852 * k.a - 10.8833 * rate); u += .28 * Math.tanh(u / .3); return clamp(u, -11, 11);
      }
      function tick() {
        const sn = Math.sin(s.th), cs = Math.cos(s.th), now = counts(); next = control(s.ax * cs + .053 * s.aw - 9.80665 * sn + .08 * gauss(), s.ax * sn - .053 * s.w * s.w + 9.80665 * cs + .08 * gauss(), s.w + .01 + .003 * gauss(), now - count); count = now; const F = pushT > 0 ? push : 0; pushT -= DT;
        for (let i = 0; i < 25; i++) { if (i === 2) s.volts = next; const h = DT / 25, rel = s.v / P.rw - s.w, tau = P.Kt / P.Rm * (s.volts - P.Ke * rel) - P.bm * rel - P.Tc * Math.tanh(rel / .2), J2 = 2 * P.Jm, a = P.mb + 2 * P.mw + 2 * P.Iw / P.rw ** 2 + J2 / P.rw ** 2, b = P.mb * P.lc * Math.cos(s.th) - J2 / P.rw, d = P.Ib + P.mb * P.lc ** 2 + J2;
          const f1 = 2 * tau / P.rw + P.mb * P.lc * s.w ** 2 * Math.sin(s.th) + F, f2 = -2 * tau + P.mb * 9.80665 * P.lc * Math.sin(s.th) + F * P.lc * Math.cos(s.th), det = a * d - b * b; s.ax = (f1 * d - b * f2) / det; s.aw = (a * f2 - b * f1) / det; s.v += h * s.ax; s.w += h * s.aw; s.x += h * s.v; s.th += h * s.w; if (Math.abs(s.th) > 1.22) { s.th = Math.sign(s.th) * 1.22; s.w = 0; s.v *= .97; s.ax = s.aw = 0; } }
        if (++n % 3 === 0) plot([s.th * DEG]);
      }
      return { demo: [["push", 5]], step(dt) { hit = Math.max(0, hit - dt); left += dt; while (left >= DT) { tick(); left -= DT; } },
        act(id, v) { if (id === "push") { push = 8; pushT = .05; hit = .45; } if (id === "hard") { push = 24; pushT = .05; hit = .45; } if (id === "drive") cmd = v / 100; if (id === "up") reset(); },
        read: () => ({ lean: (s.th * DEG).toFixed(1) + "°", volts: s.volts.toFixed(1) + " V", state: c.on ? "ok" : "bad" }), probe: () => ({ ...s, on: c.on }),
        draw(d) { const X = 340, Y = 440, m = 2.35, go = s.x * 1000 * m; d.line([[60, 518], [1140, 518]], C.dim, 3); for (let i = 0; i < 12; i++) { const a = 60 + (((i * 50 - go) % 600) + 600) % 600; d.line([[a, 530], [a - 14, 546]], C.dim, 4); } d.line([[X, 90], [X, Y]], C.mid, 5, [4, 14]);
          d.at(X, Y, s.th, () => { for (const a of [-58, 58]) d.line([[a, -50], [a, -285]], C.mid, 8); d.box(-46, -350, 92, 60, C.sun, 12); d.box(-34, -218, 68, 22, C.sky, 6); d.box(-26, -112, 52, 50, C.leaf, 6); for (const a of [55, 172, 290]) d.box(-76, -a - 4, 152, 13, C.bone, 6); });
          d.wheel(X, Y, 76, s.x / P.rw); if (hit) { const a = X - 330 + 130 * Math.min(1, (0.45 - hit) * 6); d.line([[a, 300], [a + 90, 300]], C.hot, 14); d.shape([[a + 86, 272], [a + 130, 300], [a + 86, 328]], C.hot); } plot.draw(d, 640, 150, 480, 270); } };
    },
    // PI control 200 times a second and the motor of motor_sim.c, with 0.25 N m of load.
    "motor-speed-controller"() {
      let ref = 60 * .10472, w = 0, pos = 0, sp = 0, integ = 0, volts = 0, load = 0, left = 0, n = 0; const hist = Array(10).fill(0), plot = roll([[C.mid, 5, [4, 12]], [C.hot, 8]], -220, 220);
      return { demo: [["load", 3], ["free", 3]], step(dt) { left += dt; while (left >= .001) { left -= .001; const i = (volts - .33 * w) / 2.9; w += .001 / .0018 * (.3 * i - .002 * w - (.03 + load) * Math.tanh(w / .3)); pos += .001 * w; const cnt = Math.floor(pos * 1320 / TAU), k = n % 10; sp += .2 * ((cnt - hist[k]) * TAU / 1320 / .01 - sp); hist[k] = cnt; if (++n % 5 === 0) { const e = ref - sp, u = .29 * e + integ, us = clamp(u, -12, 12); integ += .005 * (5.8 * e + 20 * (us - u)); volts = us; } if (n % 14 === 0) plot([ref / .10472, w / .10472]); } },
        act(id, v) { if (id === "speed") ref = v * .10472; if (id === "load") load = .25; if (id === "free") load = 0; }, read: () => ({ real: (w / .10472).toFixed(0), volts: volts.toFixed(1) + " V", state: load ? "bad" : "ok" }), probe: () => ({ rpm: w / .10472, volts }),
        draw(d) { d.wheel(310, 310, 190, pos); const g = load ? 0 : 60; d.box(236, 56 - g, 148, 44, load ? C.sun : C.mid, 8); d.line([[310, 56 - g], [310, -40]], C.mid, 16); plot.draw(d, 620, 130, 500, 360); } };
    },
    // What the MPU-6050 would answer: 4 g and 500 degrees a second, as set in the driver.
    "motion-sensor-driver"() {
      let want = 0, th = 0, w = 0, shake = 0, left = 0, n = 0, out = [0, 1, 0]; const plot = roll([[C.sky, 7], [C.hot, 7]], -1.4, 1.4);
      return { demo: [["shake", 5]], step(dt) { left += dt; while (left >= .005) { left -= .005; shake = Math.max(0, shake - .005); const a = 220 * (want + (shake ? .3 * Math.sin(shake * 26) * Math.min(1, shake) : 0) - th) - 26 * w; w += .005 * a; th += .005 * w; out = [-Math.sin(th) + .053 * a / 9.80665 + .008 * gauss(), Math.cos(th) - .053 * w * w / 9.80665, w * DEG + .2 * gauss()]; if (++n % 3 === 0) plot([out[0], out[2] / 180]); } },
        act(id, v) { if (id === "lean") want = v / DEG; if (id === "shake") shake = 1.8; }, read: () => ({ acc: out[0].toFixed(2) + " g", turn: out[2].toFixed(0) + " °/s", raw: String(Math.round(clamp(out[0] * 8192, -32768, 32767))) }), probe: () => ({ th, out }),
        draw(d) { d.line([[310, 330], [310, 560]], C.mid, 6, [4, 14]); d.shape([[292, 556], [328, 556], [310, 588]], C.mid); d.at(310, 300, th, () => { d.box(-200, -18, 400, 36, C.bone, 10); d.box(-70, -88, 140, 70, C.sky, 10); for (let i = -2; i < 3; i++) { d.line([[-70, -53 + i * 12], [-88, -53 + i * 12]], C.mid, 5); d.line([[70, -53 + i * 12], [88, -53 + i * 12]], C.mid, 5); } d.disc(-46, -66, 7, C.bg, C.bg, 0); d.line([[0, -100], [0, -215]], C.hot, 9); d.shape([[-18, -208], [18, -208], [0, -242]], C.hot); }); plot.draw(d, 640, 150, 480, 310); } };
    },
    // Two controllers turn the same motor by 90 degrees, as in control_compare.m. Four times slower than real.
    "motor-model"() {
      const q = { R: 2.9, L: 2.3e-3, Ke: .33, Kt: .3, J: 1.8e-3, b: 2e-3, Tc: .03 }, G = [[28.2827, 271.949, .78197], [30.2976, 200, .9455]], M = [0, 1].map(() => ({ x: [0, 0, 0], I: 0, wf: 0, old: 0, most: 0 })), plot = roll([[C.mid, 5, [4, 12]], [C.sky, 7], [C.hot, 7]], -20, 115, 400); let ref = 0, load = 0, left = 0, n = 0, wait = .4;
      function tick() { M.forEach((m, i) => { const y = Math.round(m.x[2] * 1320 / TAU) * TAU / 1320; m.wf += .2 * ((y - m.old) / .001 - m.wf); m.old = y; const e = ref - y, u = G[i][0] * e - G[i][2] * m.wf + m.I, us = clamp(u, -12, 12); m.I += .001 * (G[i][1] * e + 15 * (us - u)); for (let s = 0; s < 10; s++) { const h = 1e-4, x = m.x; x[0] += h * (us - q.R * x[0] - q.Ke * x[1]) / q.L; x[1] += h * (q.Kt * x[0] - q.b * x[1] - q.Tc * Math.tanh(x[1] / .2) - load) / q.J; x[2] += h * x[1]; } m.most = Math.max(m.most, ref ? m.x[2] / ref - 1 : 0); }); if (++n % 4 === 0) plot([ref * DEG, M[0].x[2] * DEG, M[1].x[2] * DEG]); }
      return { demo: [["turn", 4]], step(dt) { if (wait > 0 && (wait -= dt) <= 0) ref = TAU / 4; left += dt * .25; while (left >= .001) { tick(); left -= .001; } }, act(id) { if (id === "turn") { ref = ref ? 0 : TAU / 4; M.forEach((m) => { m.most = 0; }); } if (id === "press") load = .15; if (id === "free") load = 0; },
        read: () => ({ a: (M[0].x[2] * DEG).toFixed(0) + "°", b: (M[1].x[2] * DEG).toFixed(0) + "°" }), probe: () => M.map((m) => ({ deg: m.x[2] * DEG, over: m.most })),
        draw(d) { M.forEach((m, i) => { const X = 230, Y = 165 + 290 * i; d.disc(X, Y, 112, C.dark, C.bone, 16); d.line([[X, Y], [X + 100 * Math.cos(ref), Y - 100 * Math.sin(ref)]], C.mid, 5, [4, 12]); d.line([[X, Y], [X + 88 * Math.cos(m.x[2]), Y - 88 * Math.sin(m.x[2])]], i ? C.hot : C.sky, 12); d.disc(X, Y, 16, i ? C.hot : C.sky); }); plot.draw(d, 470, 100, 660, 420); } };
    },
    // Kinematics and moves as in arm_kin.c, seen from the side.
    "robot-arm"() {
      const L = [95, 120, 120, 130], lo = [0, -150, -110], hi = [160, 0, 80], m = 1.62, X = 400, Y = 545; let q = [100, -95, -60].map((a) => a / DEG), move = null, queue = [], state = "ok", mark = [170, 20], trail = [];
      const ik = (r, z, pitch) => { const wr = r - L[3] * Math.cos(pitch), wz = z - L[0] - L[3] * Math.sin(pitch), c2 = (wr * wr + wz * wz - 2 * L[1] ** 2) / (2 * L[1] * L[2]); if (Math.abs(c2) > 1) return null; const e = -Math.acos(c2), a = Math.atan2(wz, wr) - Math.atan2(L[2] * Math.sin(e), L[1] + L[2] * Math.cos(e)), o = [a, e, pitch - a - e]; return o.every((v, i) => v * DEG >= lo[i] - .01 && v * DEG <= hi[i] + .01) ? o : null; };
      const go = (r, z) => { let to = null; for (let p = -90; p <= 40 && !to; p += 10) to = ik(r, z, p / DEG); mark = [r, z]; state = to ? "ok" : "bad"; if (!to) return; const T = Math.max(.05, ...to.map((v, i) => Math.max(1.875 * Math.abs(v - q[i]) / 2.2, Math.sqrt(5.7735 * Math.abs(v - q[i]) / 8)))); move = { from: [...q], to, T, t: 0 }; };
      const joints = () => { const a = q[0], b = a + q[1], c = b + q[2], p = [[0, L[0]]]; [[a, L[1]], [b, L[2]], [c, L[3]]].forEach(([t, l]) => { const o = p.at(-1); p.push([o[0] + l * Math.cos(t), o[1] + l * Math.sin(t)]); }); return { p, c }; };
      const tour = () => { queue = [[90, 20], [90, 90], [220, 90], [220, 20], [170, 120], [170, 20]]; if (!move) go(...queue.shift()); }; go(170, 20);
      return { demo: [["tour", 12]], tap(a, b) { queue = []; go((a - X) / m, clamp((Y - b) / m, 12, 420)); }, act(id) { if (id === "tour") tour(); },
        step(dt) { if (!move) return; move.t += dt; const u = Math.min(move.t / move.T, 1), k = u * u * u * (10 + u * (-15 + 6 * u)); q = move.from.map((a, i) => a + k * (move.to[i] - a)); trail.push(joints().p[3]); if (trail.length > 150) trail.shift(); if (u === 1) { move = null; if (queue.length) go(...queue.shift()); } },
        read: () => ({ joints: q.map((a) => Math.round(a * DEG) + "°").join("  "), state }), probe: () => ({ tip: joints().p[3], mark, moving: !!move, state }),
        draw(d) { const at = ([r, z]) => [X + r * m, Y - z * m], { p, c } = joints(), [S, E, W, T] = p.map(at); d.line([[60, Y], [1140, Y]], C.dim, 3); if (trail.length > 1) d.line(trail.map(at), "#ff7a5970", 4, [4, 12]); const g = at(mark); d.ring(g[0], g[1], 20, state === "ok" ? C.leaf : C.hot, 6); d.shape([[X - 95, Y], [X - 58, S[1] + 34], [X + 58, S[1] + 34], [X + 95, Y]], C.bone); d.line([S, E], C.ink, 42); d.line([E, W], C.bone, 32);
          const n = [-Math.sin(c), Math.cos(c)], f = [Math.cos(c), Math.sin(c)], palm = [W[0] + f[0] * 95 * m * .75, W[1] - f[1] * 95 * m * .75]; d.line([W, palm], C.mid, 20); for (const s of [-1, 1]) { const o = [palm[0] + s * n[0] * 24, palm[1] - s * n[1] * 24]; d.line([[palm[0], palm[1]], o, [o[0] + f[0] * 62, o[1] - f[1] * 62]], C.mid, 11); } for (const [j, r] of [[S, 30], [E, 25], [W, 19]]) d.disc(j[0], j[1], r, C.hot); } };
    },
    // Two parallel links on each side, with the sizes of gripper.py.
    "parallel-gripper"() {
      let th = .38, want = .38; const m = 4.3, X = 600, Y = 500, F = [[-5, -5], [5, -5], [21, 3], [21, 14], [6, 24], [-4, 62], [-12, 62], [-12, 24], [-5, 14]];
      return { demo: [["close", 2.5], ["wide", 2.5]], step(dt) { th += clamp(want - th, -dt * .9, dt * .9); }, act(id, v) { if (id === "open") want = Math.asin(v / 100); if (id === "close") want = 0; if (id === "wide") want = .6109; }, read: () => ({ gap: (100 * Math.sin(th)).toFixed(0) + " mm", force: (460 / (100 * Math.cos(th))).toFixed(1) + " N" }), probe: () => ({ th }),
        draw(d) { d.box(X - 42 * m, Y - 14 * m, 84 * m, 38 * m, C.dark, 26); for (const s of [-1, 1]) { const at = (a, b) => [X + s * a * m, Y - b * m], u = 50 * Math.sin(th), v = 50 * Math.cos(th); d.line([at(28, 8), at(28 + u, 8 + v)], C.mid, 26); d.shape(F.map(([a, b]) => at(12 + u + a, v + b)), C.bone); d.line([at(u + 1, v + 28), at(u + 1, v + 61)], C.leaf, 9); const g = at(12, 0); d.at(g[0], g[1], s * th, () => { for (let i = 0; i < 16; i++) d.at(0, 0, TAU * (i + (s > 0 ? .5 : 0)) / 16, () => d.box(12 * m - 5, -5, 13, 10, C.hot, 2)); d.disc(0, 0, 11.2 * m, C.hot, C.hot, 0); }); d.line([at(12, 0), at(12 + u, v)], C.hot, 32); for (const [a, b] of [[12, 0], [28, 8], [12 + u, v], [28 + u, 8 + v]]) { const p = at(a, b); d.disc(p[0], p[1], 9, C.bg, C.bg, 0); } } } };
    },
    // The planets roll between the sun and the ring, as in gearbox.py.
    "planetary-gearbox"() {
      let phi = .35, rpm = 20; const m = 6.3, X = 340, Y = 310, gear = (z, inside) => { const p = []; for (let i = 0; i < z; i++) for (const [o, r] of [[-.29, 0], [-.14, 1], [.14, 1], [.29, 0]]) { const a = TAU * (i + o + (inside ? .5 : 0)) / z, R = z / 2 + (inside ? (r ? -1 : 1.25) : r ? .95 : -1.25); p.push([m * R * Math.cos(a), m * R * Math.sin(a)]); } return p; }, sun = gear(18), planet = gear(27), ring = gear(72, true);
      return { demo: [], step(dt) { phi += rpm * dt * TAU / 60; }, act(id, v) { if (id === "speed") rpm = v; }, read: () => ({ in: rpm.toFixed(0), out: (rpm / 5).toFixed(0), force: "× 5" }), probe: () => ({ phi }),
        draw(d) { d.disc(X, Y, 44 * m, C.bone, C.bone, 0); d.at(X, Y, 0, () => d.shape(ring, C.bg)); const c = phi / 5, at = [0, 1, 2].map((i) => c + TAU * i / 3), P = at.map((a) => [X + 22.5 * m * Math.cos(a), Y - 22.5 * m * Math.sin(a)]); at.forEach((al, i) => { const s = 18 * (al - phi) / TAU, psi = al + Math.PI - TAU / 27 * (.5 - s); d.at(P[i][0], P[i][1], -psi, () => { d.shape(planet, C.sky); d.disc(0, 0, 32, C.bg, C.bg, 0); d.disc(52, 0, 8, C.bg, C.bg, 0); }); }); d.line([...P, P[0]], C.leaf, 12); P.forEach((p) => d.disc(p[0], p[1], 14, C.leaf)); d.at(X, Y, -phi, () => { d.shape(sun, C.hot); d.disc(0, 0, 14, C.bg, C.bg, 0); d.disc(34, 0, 7, C.bg, C.bg, 0); });
          [[phi, C.hot, 170, 95], [c, C.leaf, 430, 140]].forEach(([a, color, y, r]) => { d.disc(910, y, r, C.dark, C.bone, 14); d.line([[910, y], [910 + r * .75 * Math.cos(a), y - r * .75 * Math.sin(a)]], color, 14); d.disc(910, y, 16, color); }); } };
    },
    // A* as in planner.cpp, on the same workshop. Walls grow by the radius of the robot.
    "path-planner"() {
      const rows = ("80#|#25.#52.#|#25.#52.#|#25.#52.#|#3.S21.#52.#|#25.#47.G4.#|#25.#29.7#16.#|#25.#29.7#16.#|#25.#8.7#14.7#16.#|#25.#8.7#14.7#16.#|#7.8#10.#8.7#14.7#16.#|#7.8#10.#8.7#14.7#16.#|#7.8#10.#8.7#37.#|#7.8#10.#8.7#37.#|#7.8#10.#52.#|#25.#52.#|#25.#52.#|#25.#52.#|#25.#52.#|#25.#52.#|#25.#52.#|#25.#52.#|#25.#52.#|#25.#52.#|#25.21#7.26#|#25.#25.#26.#|#11.7#7.#25.#26.#|#11.7#7.#25.#26.#|#11.7#7.#25.#26.#|#11.7#7.#25.#26.#|#11.7#7.#25.#26.#|#25.#52.#|#25.#35.8#9.#|#61.8#9.#|#32.6#23.8#9.#|#32.6#23.8#9.#|#32.6#23.8#9.#|#32.6#40.#|#32.6#13.#26.#|#32.6#13.#26.#|#25.#6.6#13.#26.#|#25.#25.#26.#|#25.#25.#26.#|#25.#25.#26.#|#25.#25.#26.#|#25.#25.#26.#|#25.#25.#26.#|#25.#25.#26.#|#25.#25.#26.#|80#").split("|").map((r) => r.replace(/(\d+)(.)/g, (_, n, c) => c.repeat(+n))), W = 80, H = 50, wall = new Uint8Array(W * H), no = new Uint8Array(W * H), at = (x, y) => y * W + x, k = 12, ox = 120, oy = 10; let S, G;
      rows.forEach((r, y) => [...r].forEach((c, x) => { if (c === "#") { wall[at(x, y)] = 1; for (let dy = -2; dy <= 2; dy++) for (let dx = -2; dx <= 2; dx++) if (dx * dx + dy * dy <= 4 && x + dx >= 0 && x + dx < W && y + dy >= 0 && y + dy < H) no[at(x + dx, y + dy)] = 1; } if (c === "S") S = [x, y]; if (c === "G") G = [x, y]; }));
      const taken = (x, y) => x < 0 || y < 0 || x >= W || y >= H || no[at(x, y)];
      const free = (a, b) => { let [x, y] = a, ix = 0, iy = 0; const dx = Math.abs(b[0] - x), dy = Math.abs(b[1] - y), sx = b[0] > x ? 1 : -1, sy = b[1] > y ? 1 : -1; while (ix < dx || iy < dy) { const c = (1 + 2 * ix) * dy - (1 + 2 * iy) * dx; if (!c) { if (taken(x + sx, y) || taken(x, y + sy)) return false; x += sx; y += sy; ix++; iy++; } else if (c < 0) { x += sx; ix++; } else { y += sy; iy++; } if (taken(x, y)) return false; } return true; };
      let seen = [], path = [], way = [], cost = 0, show = 0, pos = [...S], goal = G, state = "ok", all = false;
      function plan(from, to) {
        const D = Math.SQRT2 - 1, heur = (x, y) => { if (all) return 0; const a = Math.abs(x - to[0]), b = Math.abs(y - to[1]); return Math.max(a, b) + D * Math.min(a, b); }, g = new Float64Array(W * H).fill(Infinity), up = new Int32Array(W * H).fill(-1), done = new Uint8Array(W * H), heap = [], less = (a, b) => a[0] < b[0] || a[0] === b[0] && a[1] > b[1];
        const add = (n) => { let i = heap.push(n) - 1; while (i) { const p = i - 1 >> 1; if (!less(heap[i], heap[p])) break; [heap[i], heap[p]] = [heap[p], heap[i]]; i = p; } }, take = () => { const r = heap[0], l = heap.pop(); if (heap.length) { heap[0] = l; let i = 0; for (;;) { let m = i; for (const c of [2 * i + 1, 2 * i + 2]) if (c < heap.length && less(heap[c], heap[m])) m = c; if (m === i) break; [heap[i], heap[m]] = [heap[m], heap[i]]; i = m; } } return r; };
        const look = []; g[at(...from)] = 0; add([heur(...from), 0, ...from]);
        while (heap.length) { const [, , x, y] = take(), i = at(x, y); if (done[i]) continue; done[i] = 1; look.push([x, y]); if (x === to[0] && y === to[1]) { const p = []; for (let j = i; j >= 0; j = up[j]) p.unshift([j % W, j / W | 0]); const s = [p[0]]; let a = 0; while (a + 1 < p.length) { let b = p.length - 1; while (b > a + 1 && !free(p[a], p[b])) b--; s.push(p[b]); a = b; } return { look, p, s, cost: g[i] }; }
          for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { if (!dx && !dy) continue; const a = x + dx, b = y + dy; if (taken(a, b) || dx && dy && (taken(a, y) || taken(x, b))) continue; const n = g[i] + (dx && dy ? Math.SQRT2 : 1), j = at(a, b); if (n < g[j] - 1e-12) { g[j] = n; up[j] = i; add([n + heur(a, b), n, a, b]); } } }
        return null;
      }
      const go = () => { const from = pos.map(Math.round), r = taken(...from) || taken(...goal) ? null : plan(from, goal); state = r ? "ok" : "bad"; show = 0; if (r) { seen = r.look; path = r.p; way = r.s; cost = r.cost; } else seen = path = way = []; }, again = (a) => { all = a; pos = [...S]; goal = G; go(); }; go();
      return { demo: [["again", 11]], tap(a, b) { const c = [Math.floor((a - ox) / k), Math.floor((b - oy) / k)]; if (c[0] < 0 || c[1] < 0 || c[0] >= W || c[1] >= H) return; goal = c; go(); }, act(id) { if (id === "again" || id === "clever") again(false); if (id === "simple") again(true); },
        step(dt) { if (show < seen.length) { show += dt * Math.max(500, seen.length); return; } let d = 14 * dt; while (d > 0 && way.length > 1) { const [a, b] = way[1], l = Math.hypot(a - pos[0], b - pos[1]); if (l <= d) { pos = [a, b]; way = way.slice(1); d -= l; } else { pos = [pos[0] + (a - pos[0]) * d / l, pos[1] + (b - pos[1]) * d / l]; d = 0; } } },
        read: () => ({ looked: Math.min(seen.length, Math.floor(show)).toLocaleString("en"), state }), probe: () => ({ looked: seen.length, cost, corners: way.length, pos, goal }),
        draw(d, x) { const mid = ([a, b]) => [ox + (a + .5) * k, oy + (b + .5) * k]; x.fillStyle = "#7cd0ec38"; for (let i = 0; i < Math.min(show, seen.length); i++) x.fillRect(ox + seen[i][0] * k, oy + seen[i][1] * k, k, k); x.fillStyle = C.bone; for (let i = 0; i < W * H; i++) if (wall[i]) x.fillRect(ox + i % W * k, oy + (i / W | 0) * k, k + 1, k + 1); if (show >= seen.length && way.length > 1) d.line([pos, ...way.slice(1)].map(mid), C.hot, 8, [4, 14]); const g = mid(goal), p = mid(pos); d.disc(g[0], g[1], 14, C.leaf); d.disc(p[0], p[1], 24, C.hot); } };
    },
    // Heater, air and walls of thermal_chamber.ino. One second here is one minute there.
    "heat-chamber"() {
      let Th = 22, Ta = 22, Tw = 22, set = 40, u = 0, I = 0, v = 0, prev = 22, door = 0, left = 0, n = 0; const plot = roll([[C.mid, 5, [4, 12]], [C.hot, 8]], 15, 65, 420);
      return { demo: [["door", 10]], step(dt) { left += dt * 60; while (left >= .5) { left -= .5; for (let i = 0; i < 5; i++) { const h = .1, heat = Math.max(u, 0) * 25, fan = u < -.05 ? -u : 0; Th += h * (heat - .9 * (Th - Ta)) / 25; Ta += h * (.9 * (Th - Ta) - .8 * (Ta - Tw) - (.6 * fan + (door > 0 ? 1.5 : 0)) * (Ta - 22)) / 18; Tw += h * (.8 * (Ta - Tw) - .35 * (Tw - 22)) / 180; } door -= .5; const m = Ta + (Math.random() - .5) * .06; v += .2 * (-(m - prev) / .5 - v); prev = m; const o = .12 * (set - m) + I + .9 * v; u = clamp(o, -1, 1); I += .5 * (.0012 * (set - m) + .02 * (u - o)); if (++n % 8 === 0) plot([set, Ta]); } },
        act(id, a) { if (id === "temp") set = a; if (id === "door") door = 30; }, read: () => ({ temp: Ta.toFixed(1) + " °C", power: Math.round(Math.abs(u) * 100) + " %", state: door > 0 ? "door" : u < -.05 ? "cool" : Math.abs(Ta - set) < .6 ? "ok" : "heat" }), probe: () => ({ Ta, u, set }),
        draw(d, x) { const hot = clamp((Ta - 20) / 40, 0, 1); d.box(100, 130, 380, 380, C.bone, 26); d.box(132, 162, 316, 316, C.bg, 14); x.globalAlpha = hot * .5; d.box(132, 162, 316, 316, C.hot, 14); x.globalAlpha = 1; d.line(Array.from({ length: 9 }, (_, i) => [180 + 27.5 * i, i % 2 ? 402 : 440]), u > .02 ? C.sun : C.mid, 11); d.text(Ta.toFixed(0) + "°", 290, 330, 100, C.ink); if (door > 0) d.shape([[480, 130], [570, 96], [570, 544], [480, 510]], C.mid); else d.line([[464, 290], [464, 350]], C.mid, 10); plot.draw(d, 650, 130, 480, 360, set); } };
    },
    // The library itself (pid.c), with and without its protection, as in windup_demo.cpp.
    "pid-library"() {
      const P = [0, 5].map((kaw) => ({ kaw, I: 0, y: 0, u: 0, most: 0 })), plot = roll([[C.mid, 5, [4, 12]], [C.sky, 8], [C.hot, 8]], -.15, 1.35, 420); let set = 0, left = 0, n = 0, wait = .4; const jump = (v) => { set = v; P.forEach((p) => { p.most = 0; }); };
      return { demo: [["down", 4], ["up", 4]], step(dt) { if (wait > 0 && (wait -= dt) <= 0) jump(1); left += dt; while (left >= .01) { left -= .01; for (const p of P) { const e = set - p.y, v = 4 * e + p.I; p.u = clamp(v, -1.2, 1.2); p.I += .01 * (8 * e + p.kaw * (p.u - v)); p.y += .01 * (p.u - p.y) / .5; p.most = Math.max(p.most, set > .5 ? p.y / set - 1 : 0); } if (++n % 2 === 0) plot([set, P[0].y, P[1].y]); } }, act(id) { if (id === "up") jump(1); if (id === "down") jump(0); },
        read: () => ({ a: (P[0].most * 100).toFixed(1) + " %", b: (P[1].most * 100).toFixed(1) + " %" }), probe: () => P.map((p) => p.most), draw(d) { const y = (v) => 90 + 440 * (1 - (v + .15) / 1.5); [[150, P[0], C.sky], [270, P[1], C.hot]].forEach(([a, p, color]) => { d.line([[a, y(-.1)], [a, y(1.3)]], C.dim, 10); d.line([[a - 34, y(set)], [a + 34, y(set)]], C.mid, 6); d.disc(a, y(p.y), 30, color); }); plot.draw(d, 390, 90, 750, 440); } };
    },
    // 128 samples, a Hann window and a Fourier transform, as in vibration_monitor.ino.
    "vibration-monitor"() {
      const N = 128, FS = 512; let amp = 40, n = 0, left = 0, wave = [], bars = Array(32).fill(0), base = 0, learned = 0, streak = 0, alarm = false, f = 0, a = 0, ang = 0;
      function frame() {
        const re = []; for (let i = 0; i < N; i++) { const p = TAU * 49 * n++ / FS; re.push(amp * Math.sin(p) + 12 * Math.sin(2 * p + .7) + (Math.random() - .5) * 50); } wave = re; const mean = re.reduce((s, v) => s + v) / N, P = [];
        for (let k = 0; k < 40; k++) { let c = 0, s = 0; for (let i = 0; i < N; i++) { const v = (re[i] - mean) * .5 * (1 - Math.cos(TAU * i / N)), q = TAU * k * i / N; c += v * Math.cos(q); s -= v * Math.sin(q); } P.push((c * c + s * s) / N / N); }
        let pk = 5; for (let k = 5; k <= 30; k++) if (P[k] > P[pk]) pk = k; const [l, c, r] = [P[pk - 1], P[pk], P[pk + 1]], sum = l + c + r; f = (pk + (r - l) / sum) * FS / N; a = Math.sqrt(sum * 32 / 3); bars = P.slice(0, 32).map((v) => Math.sqrt(v * 32 / 3));
        if (learned < 12) { base += a / 12; learned++; } else { const ratio = a / Math.max(base, 5), bad = alarm ? ratio > 2.4 : ratio > 3; streak = bad !== alarm ? streak + 1 : 0; if (streak >= 3) { alarm = bad; streak = 0; } }
      }
      return { demo: [["weight", 5], ["fix", 5]], step(dt) { ang += dt * 7; left += dt; while (left >= .25) { left -= .25; frame(); } }, act(id) { if (id === "weight") amp = 190; if (id === "fix") amp = 40; },
        read: () => ({ freq: f.toFixed(0) + " Hz", strong: learned < 12 ? "..." : (a / base).toFixed(1) + " ×", state: learned < 12 ? "learn" : alarm ? "bad" : "ok" }), probe: () => ({ f, a, alarm, learned }),
        draw(d) { const big = amp > 100, X = 290 + (big ? 7 : 1) * Math.sin(ang * 6), Y = 310; d.line([[120, 540], [460, 540]], C.dim, 3); d.shape([[X - 70, Y + 90], [X + 70, Y + 90], [380, 538], [200, 538]], C.dark); d.disc(X, Y, 175, C.bone, C.bone, 0); d.at(X, Y, ang, () => { for (let i = 0; i < 6; i++) d.disc(108 * Math.cos(TAU * i / 6), 108 * Math.sin(TAU * i / 6), 24, C.bg, C.bg, 0); if (big) d.disc(148, 10, 24, C.hot); }); d.disc(X, Y, 30, C.hot); if (alarm) { d.disc(290, 66, 26, C.hot); d.ring(290, 66, 40 + 6 * Math.sin(ang * 3), "#ff7a5970", 6); } else d.disc(290, 66, 20, C.leaf);
          const A = 590, w = 540; d.line(wave.map((v, i) => [A + w * i / (N - 1), 165 - v / 210 * 100]), C.mid, 4); bars.forEach((v, i) => { const h = clamp(v / 200, .006, 1) * 230; d.box(A + i * w / 32 + 2, 540 - h, w / 32 - 4, h, Math.abs(i - f * N / FS) < 1.3 ? (alarm ? C.hot : C.sky) : C.dim, 2); }); if (learned === 12) { const y = 540 - clamp(3 * base / 200, 0, 1) * 230; d.line([[A, y], [A + w, y]], C.sun, 5, [4, 14]); } } };
    },
    // Two cars on the same road, with the numbers of quarter_car.m. Slower than real time.
    "active-suspension"() {
      const ms = 290, mu = 59, ks = 16812, cs = 1000, kt = 190000, K = [-8500.8, 2015.5, -6928.8, 142.9], cars = [0, 1].map(() => ({ x: [0, 0, 0, 0], acc: 0, sum: 0 })), road = Array(400).fill(0), plot = roll([[C.sky, 7], [C.hot, 7]], -7, 7, 300); let left = 0, bump = -1, rough = false, zr = 0, r = 0, n = 0;
      function tick(h) { let zd = 0; if (bump >= 0) { const w = 5.5556; zd = .025 * TAU * w * Math.sin(TAU * w * bump); bump += h; if (bump > 1 / w) bump = -1; } if (rough) { const q = -TAU * .22 * r + TAU * .1 * Math.sqrt(256e-6 * 20) * gauss() / Math.sqrt(h) / Math.SQRT2; r += h * q; zd += q; } zr += h * zd; if (bump < 0 && !rough) zr *= .998; cars.forEach((c, i) => { const x = c.x, F = i ? clamp(-(K[0] * x[0] + K[1] * x[1] + K[2] * x[2] + K[3] * x[3]), -1500, 1500) : 0, s = -ks * x[0] - cs * (x[1] - x[3]) + F; c.acc = s / ms; const a = (-s - kt * x[2]) / mu; x[1] += h * c.acc; x[3] += h * a; x[0] += h * (x[1] - x[3]); x[2] += h * (x[3] - zd); c.sum += (c.acc ** 2 - c.sum) * h / 3; }); if (++n % 4 === 0) { road.push(zr); road.shift(); } if (n % 10 === 0) plot([cars[0].acc, cars[1].acc]); }
      return { demo: [["bump", 5]], step(dt) { left += dt * .3; while (left >= .0005) { tick(.0005); left -= .0005; } }, act(id) { if (id === "bump") bump = 0; if (id === "rough") rough = true; if (id === "flat") { rough = false; r = 0; } }, read: () => ({ normal: Math.sqrt(cars[0].sum).toFixed(2), smart: Math.sqrt(cars[1].sum).toFixed(2) }), probe: () => cars.map((c) => Math.sqrt(c.sum)),
        draw(d) { const m = 900, g = 520; cars.forEach((c, i) => { const X = 190 + 280 * i, R = 68, wy = g - R - (c.x[2] + zr) * m, by = g - R * 2 - 130 - (c.x[2] + c.x[0] + zr) * m, color = i ? C.hot : C.sky; d.line(Array.from({ length: 41 }, (_, j) => [X + 125 - j * 6.25, g - road[399 - Math.max(0, j - 20) * 3] * m]), C.dim, 5); d.line(Array.from({ length: 10 }, (_, j) => [X + (j && j < 9 ? (j % 2 ? 24 : -24) : 0), by + (wy - by) * j / 9]), color, 9); d.disc(X, wy, R, C.dark, C.bone, 16); d.disc(X, wy, 14, color); d.box(X - 118, by - 105, 236, 105, color, 20); d.box(X - 76, by - 82, 152, 40, C.bg, 10); }); plot.draw(d, 680, 130, 450, 360); } };
    },
  };

  // One running drawing. "sheet" is the element that shows it.
  const moving = document.documentElement.classList.contains("js"), awake = new Set(); let frame = 0, last = 0;
  const loop = (now) => { frame = awake.size ? requestAnimationFrame(loop) : 0; const dt = Math.min(.05, (now - last) / 1000); last = now; for (const s of awake) s.show(dt); }, wake = () => { if (!frame && awake.size) { last = performance.now(); frame = requestAnimationFrame(loop); } };
  const watch = new IntersectionObserver((list) => { for (const { target, isIntersecting } of list) { const s = target.play; if (!s) continue; if (isIntersecting && (moving || s.panel)) awake.add(s); else awake.delete(s); } wake(); }, { rootMargin: "80px" });
  function begin(sheet, slug, panel) {
    const cv = document.createElement("canvas"), x = cv.getContext("2d"), d = pen(x), m = PLAY[slug](); let i = 0, wait = m.demo[0] ? 1.5 : 0, said = 1; sheet.append(cv);
    const outs = panel ? [...panel.querySelectorAll("[data-read]")] : [], states = panel ? [...panel.querySelectorAll("[data-state]")] : [];
    const s = { m, panel, show(dt) { const w = sheet.clientWidth, h = sheet.clientHeight, r = Math.min(devicePixelRatio || 1, 2); if (!w) return; if (cv.width !== Math.round(w * r) || cv.height !== Math.round(h * r)) { cv.width = Math.round(w * r); cv.height = Math.round(h * r); }
      if (!panel && m.demo.length && (wait -= dt) <= 0) { m.act(m.demo[i][0]); wait = m.demo[i][1]; i = (i + 1) % m.demo.length; } m.step(dt); const k = cv.width / 1200; x.setTransform(k, 0, 0, k, 0, 0); x.clearRect(0, 0, 1200, 640); m.draw(d, x);
      if (panel && (said += dt) > .12) { said = 0; const v = m.read(); for (const o of outs) if (v[o.dataset.read] != null) o.textContent = v[o.dataset.read]; for (const o of states) o.hidden = o.dataset.state !== v.state; } }, end() { awake.delete(s); watch.unobserve(sheet); cv.remove(); delete sheet.play; if (panel) panel.oninput = panel.onclick = null; } };
    if (panel) { panel.hidden = false; panel.querySelectorAll("input").forEach((e) => { e.value = e.defaultValue; }); panel.oninput = (e) => { if (e.target.matches("input")) m.act(e.target.dataset.act, +e.target.value); }; panel.onclick = (e) => { const b = e.target.closest("button"); if (b) m.act(b.dataset.act); }; if (m.tap) { cv.style.cursor = "crosshair"; cv.addEventListener("click", (e) => { const b = cv.getBoundingClientRect(); m.tap((e.clientX - b.left) / b.width * 1200, (e.clientY - b.top) / b.width * 1200); }); } }
    sheet.play = s; if (!moving && !panel) for (let j = 0; j < 160; j++) m.step(.02); s.show(0); watch.observe(sheet); return s;
  }
  const open = (box) => begin(box.querySelector(".stage"), box.dataset.run, box.querySelector(".try"));

  const shelf = document.querySelector("#projects.papers");
  if (!shelf) { document.querySelectorAll("[data-run]").forEach(open); return; }
  // The cards, and the window with the details of one project
  const dialog = document.querySelector("#play"), about = dialog.querySelector(".about"), cards = [...shelf.querySelectorAll(".card")]; let from = null, now = null; shelf.classList.add("ready");
  cards.forEach((c) => begin(c.querySelector(".stage"), c.id));
  const tab = (d, n) => { now?.end(); d.querySelectorAll("[data-tab]").forEach((b, i) => b.setAttribute("aria-pressed", i === n)); const parts = d.querySelectorAll(".part"); parts.forEach((p, i) => { p.hidden = i !== n; }); now = open(parts[n].querySelector("[data-run]")); };
  const back = () => { now?.end(); now = null; if (from) { from.append(about.firstElementChild); from = null; } };
  cards.forEach((c) => c.querySelector("h4 button").addEventListener("click", () => { back(); from = c; const d = c.querySelector(".details"); about.append(d); dialog.setAttribute("aria-label", d.querySelector("h3").textContent); dialog.showModal(); dialog.scrollTop = 0; tab(d, 0); }));
  dialog.addEventListener("close", () => { if (!dialog.open) back(); });
  dialog.addEventListener("click", (e) => { const b = e.target.closest("[data-tab]"); if (b) tab(about.firstElementChild, +b.dataset.tab); if (e.target === dialog || e.target.closest(".close")) { back(); dialog.close(); } });
})();
