// Everything that moves. Without this file, or with reduced motion, the page is complete and still.
(() => {
  const $ = (q, e = document) => e.querySelector(q), $$ = (q, e = document) => [...e.querySelectorAll(q)];
  const moving = document.documentElement.classList.contains("js"), clamp = (v) => Math.max(0, Math.min(1, v));

  // Split titles into letters, so each project can bring its name in differently. Arabic letters are joined, so Arabic words stay whole.
  if (moving) for (const h of $$(".job h3")) {
    const text = h.textContent;
    let n = 0;
    h.setAttribute("aria-label", text);
    h.innerHTML = `<span class="title" aria-hidden="true">${text.split(" ").map((w) => `<span class="word">${(/[\u0600-\u06ff]/.test(w) ? [w] : [...w]).map((c) => `<span class="ch" style="--c:${n++};--r:${(((n * 37) % 11) - 5) / 5}">${c}</span>`).join("")}</span>`).join(" ")}</span>`;
  }
  const seen = new IntersectionObserver((list) => { for (const e of list) if (e.isIntersecting) { e.target.classList.add("in"); seen.unobserve(e.target); } }, { threshold: 0.2 });
  $$(".rise, .lead, .plan, .split .fade").forEach((e) => seen.observe(e));

  // The name starts in Arabic and turns to English. Hovering turns it back.
  if (document.dir === "rtl") $(".flip").classList.add("arabic");
  else if (moving) { const name = $(".flip"); name.classList.add("arabic"); setTimeout(() => name.classList.remove("arabic"), 2600); }

  // Each project card plays its own transition every time it comes back into view.
  // It starts when a third of the card can be seen, and gets ready again only when the card is completely gone.
  const near = new IntersectionObserver((list) => { for (const e of list) { if (e.intersectionRatio >= 0.3) e.target.classList.add("in"); else if (!e.isIntersecting && moving) e.target.classList.remove("in"); } }, { threshold: [0, 0.3] });
  $$(".job").forEach((e) => near.observe(e));

  // The line at the top and the menu follow the scroll.
  const menu = $$(".top nav a[href*='#']").map((a) => [a, $(new URL(a.href).hash)]), bar = $(".progress");
  let waiting = false, here = null;
  function scroll() {
    waiting = false;
    const done = clamp(scrollY / (document.documentElement.scrollHeight - innerHeight)), at = menu.findLast(([, s]) => s && s.getBoundingClientRect().top < innerHeight / 2)?.[0] ?? null;
    bar.style.transform = `scaleX(${done})`;
    if (at !== here) { here?.classList.remove("here"); at?.classList.add("here"); here = at; }
  }
  const ask = () => { if (!waiting) { waiting = true; requestAnimationFrame(scroll); } };
  addEventListener("scroll", ask, { passive: true });
  addEventListener("resize", ask);
  scroll();
})();
