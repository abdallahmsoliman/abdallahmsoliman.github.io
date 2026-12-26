// How things get made, again and again: brainstorm, sketch, build, test, ship.
// The screen on the left is the software, the robot on the right is the machine. At the end they work together.
// Everything is a function of one clock, so the story can pause, jump and repeat without getting lost.
(() => {
  const svg = document.querySelector("#arm svg"), $$ = (q) => [...svg.querySelectorAll(q)], $ = (q) => svg.querySelector(q);
  const steps = [...document.querySelectorAll(".steps li")], words = [...document.querySelectorAll(".roll i")], moving = document.documentElement.classList.contains("js");
  const LENGTH = [3.2, 3, 3.6, 3.8, 6], TOTAL = LENGTH.reduce((a, b) => a + b);
  const A = 200, B = 200, TOOL = 46, X = 690, Y = 240, W = 136, HIGH = 92;       // the arm and the box width
  const PICK = [510, 192], PLACE = [870, 192], REST = [610, 120], ROUND = 2.4;
  const clamp = (v, a = 0, b = 1) => Math.max(a, Math.min(b, v)), mix = (a, b, t) => a + (b - a) * t, smooth = (t) => t * t * (3 - 2 * t);
  const part = (p, from, to) => smooth(clamp((p - from) / (to - from)));          // how far one piece of a step has come

  const phone = matchMedia("(max-width: 620px)");
  const notes = $$(".note"), ghosts = $$(".ghost > *"), pieces = $$(".piece"), code = $$(".code rect"), ui = $$(".ui > *"), ticks = $$(".tick"), targets = $$(".target-dot"), blocks = $$(".block");
  const screen = $(".screen-on"), codeBox = $(".code"), cursor = $(".cursor"), ring = $(".ring-click"), belts = $$(".belt"), treads = $$(".tread"), ghost = $(".ghost"), lamp = $(".live");
  const upper = $$(".upper"), fore = $$(".fore"), pivots = [0, 1, 2].map((i) => $$(".pivot" + i)), tools = $$(".tool");

  // The hand moves between these points. "arc" lifts over things, "line" goes straight.
  const TEST = [[0, REST], [1, [560, 110], "line"], [2, [800, 76], "line"], [3, [905, 172], "line"], [3.8, [905, 172], "line"]];
  const SHIP = [[0, [905, 172]], [0.75, PICK, "arc"], [0.8, PICK, "line"], [2.1, PLACE, "arc"], [3.15, PICK, "arc"], [3.2, PICK, "line"], [4.5, PLACE, "arc"], [5.4, REST, "arc"], [6, REST, "line"]];
  function along(keys, t) {
    const i = Math.max(1, keys.findIndex(([at]) => at >= t)), [ta, a] = keys[i - 1], [tb, b, way] = keys[i], u = clamp((t - ta) / (tb - ta));
    if (way === "line") return { x: mix(a[0], b[0], smooth(u)), y: mix(a[1], b[1], smooth(u)) };
    return { x: mix(a[0], b[0], smooth(clamp((u - 0.12) / 0.76))), y: u < 0.3 ? mix(a[1], HIGH, smooth(u / 0.3)) : u > 0.7 ? mix(HIGH, b[1], smooth((u - 0.7) / 0.3)) : HIGH };
  }
  const now = (clock) => { let t = clock % TOTAL, step = 0; while (t >= LENGTH[step] && step < 4) t -= LENGTH[step++]; return { step, t, p: t / LENGTH[step], round: Math.floor(clock / TOTAL) }; };
  const plan = ({ step, t }) => (step === 3 ? along(TEST, t) : step === 4 ? along(SHIP, t) : { x: REST[0], y: REST[1] });

  // Angles that bring the wrist to the right place (law of cosines). The base turns when the hand changes side.
  function joints(tip) {
    const dx = tip.x - X, turn = clamp(dx / 130, -1, 1), limit = (A + B) * 0.995;
    let r = Math.max(130, Math.abs(dx)), h = Y - (tip.y - TOOL);
    const far = Math.hypot(r, h);
    if (far > limit) { r *= limit / far; h *= limit / far; }
    const d = Math.hypot(r, h), elbow = Math.acos((A * A + B * B - d * d) / (2 * A * B)), shoulder = Math.atan2(h, r) + Math.acos((A * A + d * d - B * B) / (2 * A * d)), bend = shoulder - Math.PI + elbow;
    const ex = A * Math.cos(shoulder), ey = A * Math.sin(shoulder);
    return [[X, Y], [X + turn * ex, Y - ey], [X + turn * (ex + B * Math.cos(bend)), Y - ey - B * Math.sin(bend)]];
  }

  let word = -1;
  function say(step) {
    if (step === word) return;
    words.forEach((w, i) => { w.className = i === step ? "on" : i === word ? "gone" : ""; });
    steps.forEach((s, i) => { s.className = i === step ? "on" : i < step ? "done" : ""; });
    word = step;
  }

  function draw(clock, tip) {
    const s = now(clock), { step, t, p, round } = s, out = step === 4 ? 1 - part(p, 0.93, 1) : 1, made = step > 2 ? out : 0;
    say(step);

    // 1. Brainstorm: notes pop up and float
    notes.forEach((n, i) => {
      const k = step === 0 ? part(p, 0.04 + i * 0.1, 0.18 + i * 0.1) : step === 1 ? 1 - part(p, 0, 0.18) : 0;
      n.style.opacity = k;
      n.firstElementChild.setAttribute("transform", `translate(0 ${(5 * Math.sin(clock * 1.8 + i * 1.3) + 26 * (1 - k)).toFixed(1)}) rotate(${(i % 2 ? 3 : -3) + 1.2 * Math.sin(clock + i)}) scale(${((0.6 + 0.4 * k) * (phone.matches ? 1.5 : 1)).toFixed(3)})`);
    });

    // 2. Sketch: the lines draw themselves
    ghost.style.opacity = step === 1 ? 1 : step === 2 ? 1 - part(p, 0.7, 0.95) : 0;
    ghosts.forEach((g, i) => g.setAttribute("stroke-dashoffset", step === 1 ? (1 - part(p, 0.08 + (i / ghosts.length) * 0.55, 0.36 + (i / ghosts.length) * 0.55)).toFixed(3) : 0));

    ghosts.slice(3, 7).forEach((g) => (g.style.opacity = step === 2 ? 1 - part(p, 0, 0.1) : 1));   // the drawn screen makes room for code

    // 3. Build: code becomes a screen, parts become a robot
    const on = step === 2 ? part(p, 0, 0.14) : made;
    screen.style.opacity = on;
    codeBox.style.opacity = step === 2 ? 1 - part(p, 0.6, 0.7) : 0;
    code.forEach((c, i) => c.setAttribute("width", (c.dataset.w * (step === 2 ? part(p, 0.08 + i * 0.075, 0.17 + i * 0.075) : 1)).toFixed(1)));
    ui.forEach((u, i) => { const k = step === 2 ? part(p, 0.66 + i * 0.045, 0.78 + i * 0.045) : made; u.style.opacity = k; u.setAttribute("transform", `translate(0 ${(10 * (1 - (step === 2 ? k : 1))).toFixed(1)})`); });
    pieces.forEach((c, i) => { const k = step === 2 ? part(p, 0.06 + i * 0.21, 0.26 + i * 0.21) : made; c.style.opacity = Math.min(1, k * 1.6); c.setAttribute("transform", `translate(0 ${(-90 * (1 - (step === 2 ? k : 1))).toFixed(1)})`); });
    belts.forEach((b) => (b.style.opacity = step === 2 ? part(p, 0.6, 0.85) : made));

    // 4. Test: a click on the screen, three points for the robot
    ticks.forEach((c, i) => { const k = step === 3 ? part(t, 1 + i, 1.2 + i) : step === 4 ? out : 0; c.style.opacity = k; });
    targets.forEach((c, i) => { c.style.opacity = step === 3 ? part(p, 0, 0.08) * (1 - part(p, 0.92, 1)) : 0; c.classList.toggle("hit", step === 3 && t > 1 + i); });
    const click = t % 1, seen = step === 3 && t < 3.4;
    cursor.style.opacity = seen ? part(p, 0, 0.08) : 0;
    cursor.setAttribute("transform", `translate(${mix(400, [352, 352, 352, 352][Math.floor(t)] ?? 352, smooth(clamp(t)))} ${mix(250, 226, smooth(clamp(t)))})`);
    ring.style.opacity = seen && t > 1 ? 1 - clamp(click * 2) : 0;
    ring.setAttribute("r", 6 + 26 * clamp(click * 2));

    // 5. Ship: boxes leave the screen, the robot puts them on the belt
    lamp.style.opacity = step === 4 ? part(p, 0, 0.06) * out : 0;
    const joint = joints(tip), hand = { x: joint[2][0], y: joint[2][1] + TOOL };
    blocks.forEach((b) => (b.style.display = "none"));
    if (step === 4) for (const j of [0, 1]) {
      const u = t - ROUND * j, b = blocks[(round * 2 + j) % blocks.length];
      if (u < 0) continue;
      const x = u < 0.8 ? mix(360, PICK[0], smooth(clamp(u / 0.65))) : u < 2.1 ? hand.x : PLACE[0] + 150 * (u - 2.1), y = u >= 0.8 && u < 2.1 ? hand.y : PICK[1];
      if (x > 1250) continue;
      b.style.display = ""; b.style.opacity = out;
      b.setAttribute("transform", `translate(${(x - W / 2).toFixed(1)} ${y.toFixed(1)})`);
    }
    treads.forEach((c) => c.setAttribute("stroke-dashoffset", (step === 4 ? -150 * t : 0).toFixed(1)));

    for (const [lines, a, b] of [[upper, 0, 1], [fore, 1, 2]]) for (const l of lines) { l.setAttribute("x1", joint[a][0]); l.setAttribute("y1", joint[a][1]); l.setAttribute("x2", joint[b][0]); l.setAttribute("y2", joint[b][1]); }
    pivots.forEach((group, i) => group.forEach((c) => c.setAttribute("transform", `translate(${joint[i][0]} ${joint[i][1]})`)));
    tools.forEach((c) => c.setAttribute("transform", `translate(${joint[2][0]} ${joint[2][1]})`));
  }

  const FINISHED = LENGTH.slice(0, 4).reduce((a, b) => a + b) + 1.5;              // the still picture: both work together
  let clock = moving ? 0 : FINISHED, last = 0, frame = 0, visible = true, held = null, over = false;
  const tip = plan(now(clock));
  function loop(time) {
    frame = 0;
    const dt = Math.min(0.05, (time - last) / 1000);
    last = time;
    if (!held && !over) {
      const goal = plan(now(clock + dt)), far = Math.hypot(goal.x - tip.x, goal.y - tip.y);
      if (far > 25) { const k = 1 - Math.exp(-9 * dt); tip.x += (goal.x - tip.x) * k; tip.y += (goal.y - tip.y) * k; }   // on the way back to work
      else { clock += dt; Object.assign(tip, plan(now(clock))); }
    } else if (held) { const k = 1 - Math.exp(-9 * dt); tip.x += (held.x - tip.x) * k; tip.y += (held.y - tip.y) * k; }
    draw(clock, tip);
    wake();
  }
  const wake = () => { if (!frame && visible && !document.hidden) frame = requestAnimationFrame(loop); };

  if (moving) {
    // Press and hold to move the robot by hand, once it is built.
    const at = (e) => { const q = new DOMPoint(e.clientX, e.clientY).matrixTransform(svg.getScreenCTM().inverse()); return { x: clamp(q.x, 330, 1050), y: clamp(q.y, 40, 215) }; };
    svg.addEventListener("pointerdown", (e) => { if (e.target.closest("a") || e.button || now(clock).step < 3) return; held = at(e); svg.setPointerCapture(e.pointerId); svg.classList.add("held"); });
    svg.addEventListener("pointermove", (e) => { if (held) held = at(e); });
    for (const end of ["pointerup", "pointercancel"]) svg.addEventListener(end, () => { held = null; svg.classList.remove("held"); });
    for (const b of blocks) { for (const e of ["pointerenter", "focus"]) b.addEventListener(e, () => (over = true)); for (const e of ["pointerleave", "blur"]) b.addEventListener(e, () => (over = false)); }
    new IntersectionObserver(([e]) => { visible = e.isIntersecting; last = performance.now(); wake(); }).observe(svg);
    document.addEventListener("visibilitychange", () => { last = performance.now(); wake(); });
  }
  const zoom = () => svg.setAttribute("viewBox", phone.matches ? "36 0 1010 304" : "0 0 1200 304");
  phone.addEventListener("change", zoom);
  zoom();
  draw(clock, tip);
  last = performance.now();
  if (moving) wake();
  window.cycle = { show(step, t = 0) { clock = LENGTH.slice(0, step).reduce((a, b) => a + b, 0) + t; Object.assign(tip, plan(now(clock))); draw(clock, tip); }, pause(v) { over = v; } };
})();
