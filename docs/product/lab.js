// Simple moving pictures of the university reports. The shapes come from the reports' own models (lab.json).
(() => {
  const root = document.querySelector("#lab"), data = JSON.parse(document.querySelector("#lab-data").textContent);
  const moving = document.documentElement.classList.contains("js"), TAU = 2 * Math.PI;
  const $$ = (q) => [...root.querySelectorAll(q)];
  const make = (svg, tag, attributes) => { const e = document.createElementNS("http://www.w3.org/2000/svg", tag); for (const k in attributes) e.setAttribute(k, attributes[k]); return svg.appendChild(e); };
  const path = (points) => "M" + points.map((q) => q[0].toFixed(1) + " " + q[1].toFixed(1)).join("L");
  const scenes = {};

  // Ski jump: the first way it sways, kept small, with snow and a skier.
  scenes.ski = (svg) => {
    const { nodes, beams, sway } = data.ski, S = 8.7, px = (x) => 48 + x * S, py = (y) => 588 - y * S;
    const flakes = Array.from({ length: moving ? 34 : 0 }, (_, i) => ({ x: (i * 379) % 1200, y: (i * 211) % 620, v: 28 + ((i * 17) % 30), e: make(svg, "circle", { r: 2 + (i % 3), class: "flake" }) }));
    make(svg, "path", { d: "M20 588H1180", class: "ground" });
    const lines = [2, 1, 3].map((k) => make(svg, "path", { class: "beam b" + k })), rider = make(svg, "circle", { r: 12, class: "rider" });
    // A beam bends as a cubic between its two ends.
    const curve = ([a, b], k) => {
      const [xa, ya] = nodes[a - 1], [xb, yb] = nodes[b - 1], L = Math.hypot(xb - xa, yb - ya), c = (xb - xa) / L, s = (yb - ya) / L, u = sway, i = 3 * (a - 1), j = 3 * (b - 1);
      const p = [u[i] * c + u[i + 1] * s, -u[i] * s + u[i + 1] * c, u[i + 2], u[j] * c + u[j + 1] * s, -u[j] * s + u[j + 1] * c, u[j + 2]];
      return Array.from({ length: 9 }, (_, n) => {
        const t = n / 8, w = (1 - 3 * t * t + 2 * t ** 3) * p[1] + L * (t - 2 * t * t + t ** 3) * p[2] + (3 * t * t - 2 * t ** 3) * p[4] + L * (t ** 3 - t * t) * p[5], v = p[0] * (1 - t) + p[3] * t;
        return [px(xa + t * (xb - xa) + k * (v * c - w * s)), py(ya + t * (yb - ya) + k * (v * s + w * c))];
      });
    };
    return (time) => {
      const k = moving ? 1.6 * Math.sin(TAU * 0.35 * time) : 0, drawn = beams.map((b) => curve(b, k));
      [2, 1, 3].forEach((kind, i) => lines[i].setAttribute("d", beams.map((b, n) => (b[2] === kind ? path(drawn[n]) : "")).join("")));
      const way = drawn.filter((_, n) => beams[n][2] === 3).flat(), t = moving ? Math.min(1, (time % 5.5) / 3.4) ** 2 : 0.4, n = Math.round(t * (way.length - 1));
      rider.setAttribute("cx", way[n][0]); rider.setAttribute("cy", way[n][1] - 15);
      for (const f of flakes) { f.e.setAttribute("cx", (f.x + 14 * Math.sin(time * 0.7 + f.x)).toFixed(1)); f.e.setAttribute("cy", ((f.y + f.v * time) % 600).toFixed(1)); }
    };
  };

  // Canopy: every dot is one laser measurement.
  scenes.canopy = (svg) => {
    const { x, y, shape } = data.canopy, x0 = Math.min(...x), y0 = Math.min(...y), S = Math.min(1080 / (Math.max(...x) - x0), 760 / (Math.max(...y) - y0));
    const left = (1200 - (Math.max(...x) - x0) * S) / 2, order = x.map((_, i) => i).sort((a, b) => y[b] - y[a]);
    const at = order.map((i) => [left + (x[i] - x0) * S, 540 - (y[i] - y0) * S * 0.6]);
    at.forEach(([cx, cy]) => make(svg, "circle", { cx, cy, r: 4, class: "shade" }));
    const dots = at.map(([cx, cy], n) => { const e = make(svg, "circle", { cx, cy, r: 10 }); e.style.fill = `color-mix(in oklab, #ff7a59 ${Math.round(Math.abs(shape[order[n]]) * 100)}%, #f4f4f2)`; return e; });
    return (time) => { const s = moving ? Math.sin(TAU * 0.3466 * time) : 0.8; dots.forEach((c, n) => c.setAttribute("cy", (at[n][1] - 80 * shape[order[n]] * s).toFixed(1))); };
  };

  // Beam: its four natural shapes, one after the other.
  scenes.beam = (svg) => {
    const g = [1.8751041, 4.6940911, 7.8547574, 10.9955407], N = 60;
    const shapes = g.map((v) => { const s = (Math.cosh(v) + Math.cos(v)) / (Math.sinh(v) + Math.sin(v)); return Array.from({ length: N + 1 }, (_, i) => { const b = (v * i) / N; return (Math.cosh(b) - Math.cos(b) - s * (Math.sinh(b) - Math.sin(b))) / 2; }); });
    const echoes = [0.35, 0.65].flatMap(() => [make(svg, "path", { class: "echo" }), make(svg, "path", { class: "echo" })]), beam = make(svg, "path", { class: "beam b3" });
    make(svg, "path", { d: "M130 150V470", class: "wall" });
    const line = (shape, size) => path(shape.map((v, i) => [130 + (960 * i) / N, 310 - size * v]));
    return (time) => {
      const turn = moving ? time / 4 : 1.5, k = Math.floor(turn) % 4, calm = moving ? Math.sin(Math.PI * (turn % 1)) ** 0.6 : 1, size = [170, 150, 130, 115][k] * calm;
      [1, -1, 0.55, -0.55].forEach((s, i) => echoes[i].setAttribute("d", line(shapes[k], size * s)));
      beam.setAttribute("d", line(shapes[k], size * (moving ? Math.sin(TAU * (0.7 + 0.25 * k) * time) : 1)));
    };
  };

  // Robot arm: side view of the ABB IRB 120 with the link lengths from the report.
  scenes.robot = (svg) => {
    const S = 0.7, X = 400, Y = 580;
    const joints = (t) => {
      const a = 0.3 + 0.36 * Math.sin(t), b = 0.16 + 0.22 * Math.sin(2 * t + 0.6), c = a + b, w = c + 0.5 * Math.sin(t + 1), p = [[0, 60], [0, 290]];
      const add = (x, y) => p.push([p.at(-1)[0] + x, p.at(-1)[1] + y]);
      add(270 * Math.sin(a), 270 * Math.cos(a)); add(70 * Math.sin(c), 70 * Math.cos(c)); add(302 * Math.cos(c), -302 * Math.sin(c)); add(72 * Math.cos(w), -72 * Math.sin(w));
      return p.map(([x, y]) => [X + x * S, Y - y * S]);
    };
    make(svg, "path", { d: "M20 580H1180", class: "ground" });
    make(svg, "path", { d: path(Array.from({ length: 121 }, (_, i) => joints((TAU * i) / 120)[5])), class: "trace" });
    make(svg, "path", { d: `M${X - 80} 580l18-44h124l18 44z`, class: "metal" });
    const arm = make(svg, "path", { class: "limb" }), hand = make(svg, "path", { class: "limb hand" }), pivots = [30, 26, 18].map((r) => make(svg, "circle", { r, class: "pin" })), dot = make(svg, "circle", { r: 9, class: "rider" });
    return (time) => {
      const p = joints(time * 0.8);
      arm.setAttribute("d", path(p.slice(0, 5))); hand.setAttribute("d", path(p.slice(4)));
      [p[1], p[2], p[4]].forEach(([x, y], i) => { pivots[i].setAttribute("cx", x); pivots[i].setAttribute("cy", y); });
      dot.setAttribute("cx", p[5][0]); dot.setAttribute("cy", p[5][1]);
    };
  };

  // Car safety: four temperature sensors, one of them faulty, and a fan with the speed steps of the program.
  scenes.car = (svg) => {
    make(svg, "rect", { x: 130, y: 170, width: 400, height: 290, rx: 26, class: "metal" });
    for (let i = 0; i < 5; i++) make(svg, "path", { d: `M${190 + i * 70} 130V170`, class: "pipe" });
    const heat = make(svg, "rect", { x: 156, y: 196, width: 348, height: 238, rx: 14 });
    const sensors = [[230, 260], [430, 260], [230, 370], [430, 370]].map(([cx, cy]) => make(svg, "circle", { cx, cy, r: 22, class: "sensor" }));
    make(svg, "circle", { cx: 850, cy: 315, r: 200, class: "ring" });
    const fan = make(svg, "g", {});
    for (let i = 0; i < 5; i++) make(fan, "path", { d: "M0 0C40-60 120-110 60-172-30-190-40-80 0 0", transform: `rotate(${i * 72})`, class: "blade" });
    make(fan, "circle", { r: 30, class: "pin" });
    let last = 0, angle = 0;
    return (time) => {
      const temp = 78 - 38 * Math.cos(time * 0.55), step = temp < 30 ? 0 : temp < 60 ? 0.25 : temp < 90 ? 0.5 : temp < 120 ? 0.75 : 1, bad = moving && time % 9 > 5 ? 3 : -1;
      angle += Math.min(0.1, Math.max(0, time - last)) * 620 * step; last = time;
      fan.setAttribute("transform", `translate(850 315) rotate(${angle.toFixed(1)})`);
      heat.style.fill = `color-mix(in oklab, #ff7a59 ${Math.round(temp * 0.8)}%, #26262b)`;
      sensors.forEach((s, i) => s.classList.toggle("off", i === bad));
    };
  };

  // Elevator: three floors, doors that open at each stop, and a lamp for the floor.
  scenes.lift = (svg) => {
    const floors = [440, 260, 80], stops = [0, 2, 1, 0];
    make(svg, "rect", { x: 470, y: 50, width: 260, height: 540, rx: 10, class: "shaft" });
    floors.forEach((y) => make(svg, "path", { d: `M250 ${y + 144}H470M730 ${y + 144}H950`, class: "ground" }));
    const lamps = floors.map((y) => make(svg, "circle", { cx: 790, cy: y + 72, r: 15, class: "lamp" })), rope = make(svg, "path", { class: "rope" }), cabin = make(svg, "g", {});
    make(cabin, "rect", { x: 490, width: 220, height: 144, rx: 8, class: "metal" }); make(cabin, "rect", { x: 502, y: 12, width: 196, height: 126, class: "glow-box" });
    const doors = [502, 600].map((x) => make(cabin, "rect", { x, y: 12, width: 98, height: 126, class: "door" }));
    return (time) => {
      const t = (moving ? time : 2.9) % 12, i = Math.floor(t / 4), u = t % 4, a = floors[stops[i]], b = floors[stops[i + 1]], m = Math.min(1, u / 2.2), y = a + (b - a) * m * m * (3 - 2 * m);
      const open = u < 2.3 ? 0 : Math.sin((Math.PI * (u - 2.3)) / 1.7) ** 0.5;
      cabin.setAttribute("transform", `translate(0 ${y.toFixed(1)})`); rope.setAttribute("d", `M600 50V${y.toFixed(1)}`);
      doors[0].setAttribute("width", 98 - 84 * open); doors[1].setAttribute("width", 98 - 84 * open); doors[1].setAttribute("x", 600 + 84 * open);
      lamps.forEach((l, n) => l.classList.toggle("lit", Math.abs(floors[n] - y) < 60));
    };
  };

  // Motor: the wheel follows a moving target, a little behind it.
  scenes.motor = (svg) => {
    const goal = (t) => 1.15 * Math.sin(1.3 * t), real = (t) => 1.1 * Math.sin(1.3 * t - 0.28), wave = (f, time) => path(Array.from({ length: 91 }, (_, i) => [620 + i * 5.6, 310 - 130 * f(time - (90 - i) * 0.07)]));
    make(svg, "circle", { cx: 320, cy: 310, r: 190, class: "metal" }); make(svg, "circle", { cx: 320, cy: 310, r: 150, class: "dish" });
    const ghost = make(svg, "path", { d: "M0 0V-172", class: "target" }), needle = make(svg, "path", { d: "M0 0V-150", class: "beam b3" }); make(svg, "circle", { cx: 320, cy: 310, r: 26, class: "pin" });
    make(svg, "path", { d: "M620 310H1124", class: "ground" });
    const a = make(svg, "path", { class: "target" }), b = make(svg, "path", { class: "beam b3" });
    return (time) => {
      ghost.setAttribute("transform", `translate(320 310) rotate(${(goal(time) * 57.3).toFixed(1)})`); needle.setAttribute("transform", `translate(320 310) rotate(${(real(time) * 57.3).toFixed(1)})`);
      a.setAttribute("d", wave(goal, time)); b.setAttribute("d", wave(real, time));
    };
  };

  // Inverter: a flat battery voltage becomes a small square wave, then a large one.
  scenes.power = (svg) => {
    const square = (x, w, h, time) => { let d = `M${x} ${310 - (Math.floor(time) % 2 ? -h : h)}`; const p = 60, o = (time % 1) * p; let up = Math.floor(time) % 2 === 0; for (let q = p - o; q < w; q += p) { d += `H${(x + q).toFixed(1)}`; up = !up; d += `V${310 - (up ? h : -h)}`; } return d + `H${x + w}`; };
    make(svg, "rect", { x: 70, y: 215, width: 190, height: 190, rx: 16, class: "metal" }); make(svg, "path", { d: "M110 215v-28h36v28M184 215v-28h36v28", class: "pipe" });
    make(svg, "text", { x: 165, y: 325, class: "big" }).textContent = "12 V";
    make(svg, "path", { d: "M260 310H350", class: "beam b3" });
    for (const cx of [560, 660]) for (const cy of [232, 284, 336, 388]) make(svg, "circle", { cx, cy, r: 32, class: "coil" });
    make(svg, "path", { d: "M602 190V430M618 190V430", class: "coil" });    const small = make(svg, "path", { class: "beam b3" }), large = make(svg, "path", { class: "beam b3" });
    make(svg, "text", { x: 955, y: 560, class: "big light" }).textContent = "220 V";
    return (time) => { small.setAttribute("d", square(350, 130, 26, time * 1.6)); large.setAttribute("d", square(780, 350, 150, time * 1.6)); };
  };

  // Ball and beam: the ball is pushed away and the beam tilts to bring it back.
  scenes.ball = (svg) => {
    make(svg, "path", { d: "M20 560H1180", class: "ground" }); make(svg, "path", { d: "M600 300l70 260H530z", class: "metal" });
    const rod = make(svg, "path", { class: "limb hand" }), beam = make(svg, "g", {}), wheel = make(svg, "g", {});
    make(beam, "rect", { x: -400, y: 0, width: 800, height: 22, rx: 8, class: "part" }); make(beam, "rect", { x: -424, y: -74, width: 26, height: 96, rx: 5, class: "sensor" });
    const ball = make(beam, "circle", { r: 38, cy: -38, class: "pin" });
    make(wheel, "circle", { r: 46, class: "pin" }); make(wheel, "path", { d: "M0 0H40", class: "spoke" }); make(svg, "circle", { cx: 600, cy: 300, r: 15, class: "part" });
    return (time) => {
      const n = Math.floor(time / 6), t = time % 6, s = n % 2 ? 1 : -1, e = Math.exp(-0.75 * t), r = s * 270 * (e * Math.cos(1.7 * t) * Math.min(1, t * 3)), v = -s * 270 * e * (0.75 * Math.cos(1.7 * t) + 1.7 * Math.sin(1.7 * t));
      const tilt = Math.max(-11, Math.min(11, -(r * 0.035 + v * 0.02))), a = (tilt * Math.PI) / 180, x = 600 + 340 * Math.cos(a), y = 311 + 340 * Math.sin(a);
      beam.setAttribute("transform", `translate(600 290) rotate(${tilt.toFixed(2)})`); ball.setAttribute("cx", r.toFixed(1));
      wheel.setAttribute("transform", `translate(960 500) rotate(${(-150 + tilt * 3).toFixed(1)})`); const w = ((-150 + tilt * 3) * Math.PI) / 180;
      rod.setAttribute("d", `M${x.toFixed(1)} ${y.toFixed(1)}L${(960 + 40 * Math.cos(w)).toFixed(1)} ${(500 + 40 * Math.sin(w)).toFixed(1)}`);
    };
  };

  // A layered block whose surface sinks at some places. Used for the hail shield and the sidewalk.
  const block = (svg, top, mid, low) => {
    const upper = make(svg, "path", { class: "soft" }), lower = make(svg, "path", { class: "hard" });
    return (sink) => {
      const X = Array.from({ length: 61 }, (_, i) => 110 + (980 * i) / 60), a = X.map((x) => [x, top + sink(x)]), b = X.map((x) => [x, mid + sink(x) * 0.35]);
      upper.setAttribute("d", path([...a, ...b.toReversed()]) + "z"); lower.setAttribute("d", path([...b, [1090, low], [110, low]]) + "z");
    };
  };
  scenes.hail = (svg) => {
    const draw = block(svg, 330, 420, 560), stones = [[300, 0], [620, 1.3], [880, 2.5], [470, 3.6]].map(([x, d]) => ({ x, d, e: make(svg, "circle", { r: 34, class: "ice" }) }));
    return (time) => {
      const dents = [];
      for (const s of stones) {
        const t = (time + s.d) % 4.8, fall = 1.1, hit = t - fall;
        s.e.setAttribute("cx", hit < 0 ? s.x + hit * 90 : s.x + hit * 150); s.e.setAttribute("cy", hit < 0 ? 298 - 400 * (1 - (t / fall) ** 2) : 298 - 330 * hit + 420 * hit * hit * (hit < 0.9 ? 1 : 1.6)); s.e.style.opacity = hit > 0.9 ? 0 : 1;
        if (hit > 0) dents.push([s.x, 46 * Math.exp(-2.6 * hit) * Math.cos(9 * hit)]);
      }
      draw((x) => dents.reduce((sum, [c, d]) => sum + d * Math.exp(-(((x - c) / 90) ** 2)), 0));
    };
  };
  scenes.walk = (svg) => {
    const draw = block(svg, 400, 470, 560), feet = [0, 1].map(() => make(svg, "path", { d: "M-44 0V-70H4c4 34 58 28 60 70z", class: "shoe" }));
    return (time) => {
      const load = [];
      feet.forEach((f, i) => {
        const t = time * 0.75 + i * 0.5, n = Math.floor(t), u = t % 1, down = u < 0.55, step = (n * 300 + i * 150 + (down ? 0 : 300 * ((u - 0.55) / 0.45))) % 1200, x = 60 + step, lift = down ? 0 : 90 * Math.sin((Math.PI * (u - 0.55)) / 0.45), press = down ? 30 * Math.sin((Math.PI * u) / 0.55) : 0;
        load.push([x, press]); f.setAttribute("transform", `translate(${x.toFixed(1)} ${(400 - lift + press).toFixed(1)})`); f.style.opacity = x > 1090 || x < 110 ? 0 : 1;
      });
      draw((x) => load.reduce((s, [c, d]) => s + d * Math.exp(-(((x - c) / 80) ** 2)), 0));
    };
  };

  // Sensors: a hammer hits a hanging bar and five sensors ride on its vibration.
  scenes.sensors = (svg) => {
    make(svg, "path", { d: "M300 40V300M900 40V300", class: "rope" });
    const bar = make(svg, "path", { class: "beam b3 thick" }), dots = [0.04, 0.3, 0.5, 0.72, 0.96].map((p) => ({ p, e: make(svg, "circle", { r: 24, class: "sensor" }) })), hammer = make(svg, "path", { d: "M-34-60H34V0H-34zM-9-60V-240H9V-60z", class: "part" });
    const shape = (p) => 0.6 * (Math.cos(4.73 * (p - 0.5)) * 1.1 - 0.35) + 0.4 * Math.sin(3 * Math.PI * p);
    return (time) => {
      const t = time % 4.2, ring = t < 0.5 ? 0 : 62 * Math.exp(-0.95 * (t - 0.5)) * Math.sin(8 * (t - 0.5)), y = (p) => 330 + ring * shape(p), swing = t < 0.5 ? 1 - t / 0.5 : Math.min(1, (t - 0.5) / 1.4);
      bar.setAttribute("d", path(Array.from({ length: 61 }, (_, i) => [130 + (940 * i) / 60, y(i / 60)])));
      dots.forEach(({ p, e }) => { e.setAttribute("cx", 130 + 940 * p); e.setAttribute("cy", y(p)); });
      hammer.setAttribute("transform", `translate(505 ${(306 - 80 * swing).toFixed(1)}) rotate(${(-16 * swing).toFixed(1)})`);
    };
  };

  // Burr: a scan line measures the height of a rough edge.
  scenes.burr = (svg) => {
    const N = 90, rough = Array.from({ length: N + 1 }, (_, i) => 26 + 20 * Math.sin(i * 0.9) * Math.sin(i * 0.37) + 13 * Math.sin(i * 2.3)), X = (i) => 150 + (900 * i) / N;
    make(svg, "path", { d: path([[150, 130], [1050, 130], ...rough.map((h, i) => [X(i), 400 + h]).toReversed()]) + "z", class: "part" });
    make(svg, "path", { d: "M110 400H1090", class: "target" });
    const bars = make(svg, "path", { class: "beam b3 thin" }), scan = make(svg, "path", { d: "M0 80V520", class: "scan" });
    return (time) => {
      const u = moving ? Math.min(1, (time % 5) / 3.8) : 1, n = Math.floor(u * N);
      scan.setAttribute("transform", `translate(${X(u * N).toFixed(1)} 0)`);
      bars.setAttribute("d", Array.from({ length: Math.floor(n / 3) + 1 }, (_, k) => `M${X(k * 3).toFixed(1)} 400V${(400 + rough[k * 3]).toFixed(1)}`).join(""));
    };
  };

  // Every card draws itself, but only while it can be seen. A click opens the details with the same picture, larger.
  const cards = $$(".card"), dialog = document.querySelector("#more"), stage = dialog.querySelector(".stage"), about = dialog.querySelector(".about");
  const live = new Map(), draws = new Map(cards.map((c) => { const svg = c.querySelector("svg"); return [c, svg && scenes[c.dataset.scene]?.(svg)]; }));
  let frame = 0;
  const loop = (now) => { frame = 0; for (const f of live.values()) f(moving ? now / 1000 : 1.4); if (moving && live.size) frame = requestAnimationFrame(loop); };
  const wake = () => { if (!frame) frame = requestAnimationFrame(loop); };
  const watch = new IntersectionObserver((list) => { for (const { target: c, isIntersecting } of list) { const f = draws.get(c); if (isIntersecting && f) live.set(c, f); else if (!c.classList.contains("away")) live.delete(c); } wake(); }, { rootMargin: "80px" });
  root.classList.add("ready");
  // The picture moves into the window and always goes back to its own card.
  let from = null;
  const putBack = () => { if (!from) return; from.querySelector(".stage").append(stage.firstElementChild); from.classList.remove("away"); from = null; about.textContent = ""; wake(); };
  const shut = () => { putBack(); dialog.close(); };
  cards.forEach((c) => {
    watch.observe(c);
    c.querySelector("button").addEventListener("click", () => {
      putBack();
      from = c;
      c.classList.add("away"); stage.append(c.querySelector(".stage").firstElementChild); about.innerHTML = c.querySelector(".details").innerHTML;
      if (!dialog.open) dialog.showModal();
      dialog.scrollTop = 0; wake();
    });
  });
  dialog.addEventListener("close", () => { if (!dialog.open) putBack(); });   // the Escape key
  dialog.addEventListener("click", (e) => { if (e.target === dialog || e.target.closest(".close")) shut(); });
})();
