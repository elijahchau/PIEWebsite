(() => {
  const reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;
  const clamp = (v, a, b) => Math.min(b, Math.max(a, v));

  /* ================= HERO: scroll-scrubbed exploded view ================= */
  const FRAME_COUNT = 180;      // assets/frames/f001.webp … f180.webp (12 s @ 15 fps)
  const HOLD_FRAME = 90;        // fully exploded (6.0 s): callouts are drawn for this frame
  const frameSrc = i => `assets/frames/f${String(i + 1).padStart(3, '0')}.webp`;

  const hero = document.querySelector('.hero');
  const canvas = document.getElementById('heroCanvas');
  const ctx = canvas.getContext('2d');
  const callouts = document.getElementById('heroCallouts');
  const title = document.getElementById('heroTitle');
  const hudLabel = document.getElementById('hudLabel');
  const hudBar = document.getElementById('hudBar');
  const hudHint = document.getElementById('hudHint');

  const frames = new Array(FRAME_COUNT);
  let current = -1;

  function load(i) {
    if (frames[i]) return frames[i];
    const img = new Image();
    img.decoding = 'async';
    img.src = frameSrc(i);
    img.onload = () => { img.ready = true; if (Math.abs(i - target) < 3) draw(target, true); };
    frames[i] = img;
    return img;
  }
  // load the first frame + key frames first, then everything else in order
  [0, HOLD_FRAME, FRAME_COUNT - 1].forEach(load);
  const order = [];
  for (let step = 32; step >= 1; step = step >> 1)
    for (let i = 0; i < FRAME_COUNT; i += step) order.push(i);
  let qi = 0;
  (function pump() {
    let n = 0;
    while (qi < order.length && n < 8) { if (!frames[order[qi]]) { load(order[qi]); n++; } qi++; }
    if (qi < order.length) setTimeout(pump, 60);
  })();

  function nearestReady(i) {
    for (let d = 0; d < FRAME_COUNT; d++) {
      if (frames[i - d]?.ready) return frames[i - d];
      if (frames[i + d]?.ready) return frames[i + d];
    }
    return null;
  }
  function draw(i, force) {
    if (i === current && !force) return;
    const img = frames[i]?.ready ? frames[i] : nearestReady(i);
    if (!img) return;
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.drawImage(img, 0, 0, canvas.width, canvas.height);
    if (frames[i]?.ready) current = i;
  }

  // scroll progress → frame. 0–.08 hold assembled, .08–.42 explode, .42–.68 hold exploded (callouts), .68–1 reassemble
  let target = 0;
  function heroProgress() {
    const r = hero.getBoundingClientRect();
    return clamp(-r.top / (r.height - innerHeight), 0, 1);
  }
  function frameFor(p) {
    if (p < .08) return 0;
    if (p < .42) return Math.round(((p - .08) / .34) * HOLD_FRAME);
    if (p < .68) return HOLD_FRAME;
    return Math.round(HOLD_FRAME + ((p - .68) / .32) * (FRAME_COUNT - 1 - HOLD_FRAME));
  }
  function updateHero() {
    const p = heroProgress();
    target = reduce ? HOLD_FRAME : frameFor(p);
    draw(target);
    const exploded = reduce || (p >= .42 && p < .68);
    callouts.classList.toggle('show', exploded);
    title.style.opacity = clamp(1 - (p - .04) / .1, 0, 1);
    title.style.transform = `translateY(${-p * 120}px)`;
    hudLabel.textContent = p < .08 ? 'ASSEMBLED' : p < .42 ? 'EXPLODING' : p < .68 ? 'EXPLODED' : p < .99 ? 'REASSEMBLING' : 'ASSEMBLED';
    hudBar.style.width = (p * 100).toFixed(1) + '%';
    hudHint.style.opacity = p > .02 ? 0 : 1;
  }

  /* ================= NAV: active link + progress ================= */
  const links = [...document.querySelectorAll('.nav nav a')];
  const sections = links.map(a => document.querySelector(a.getAttribute('href')));
  const navProgress = document.getElementById('navProgress');
  function updateNav() {
    const y = scrollY + innerHeight * .35;
    let idx = -1;
    sections.forEach((s, i) => { if (s && s.offsetTop <= y) idx = i; });
    links.forEach((a, i) => a.classList.toggle('active', i === idx));
    const max = document.documentElement.scrollHeight - innerHeight;
    navProgress.style.width = (scrollY / max * 100).toFixed(2) + '%';
  }

  /* ================= MECHANICAL: spotlight walkthrough ================= */
  const steps = [...document.querySelectorAll('.step')];
  const hole = document.getElementById('spotHole');
  const ring = document.getElementById('spotRing');
  function setSpot(step) {
    const [cx, cy, rx, ry] = step.dataset.spot.split(',').map(Number);
    for (const el of [hole, ring]) {
      el.setAttribute('cx', cx); el.setAttribute('cy', cy);
      el.setAttribute('rx', rx); el.setAttribute('ry', ry);
    }
    steps.forEach(s => s.classList.toggle('active', s === step));
  }
  function updateSteps() {
    const mid = innerHeight * .5;
    let best = null, bestD = Infinity;
    for (const s of steps) {
      const r = s.getBoundingClientRect();
      const d = r.top > mid ? r.top - mid : r.bottom < mid ? mid - r.bottom : 0;
      if (d < bestD) { bestD = d; best = s; }
    }
    if (best && !best.classList.contains('active')) setSpot(best);
  }

  /* ================= scroll loop ================= */
  let ticking = false;
  function onScroll() {
    if (ticking) return;
    ticking = true;
    requestAnimationFrame(() => { updateHero(); updateNav(); updateSteps(); ticking = false; });
  }
  addEventListener('scroll', onScroll, { passive: true });
  addEventListener('resize', onScroll);
  onScroll();

  /* ================= reveal + "explode-in" groups ================= */
  document.querySelectorAll('.reveal-explode, .reveal-stagger').forEach(group => {
    const kids = [...group.children];
    kids.forEach((el, n) => {
      el.style.setProperty('--n', n);
      if (group.classList.contains('reveal-explode')) {
        // push each child outward from the group's centre, like an exploded assembly
        const t = kids.length === 1 ? 0 : n / (kids.length - 1) - .5;   // -0.5 … 0.5
        const ang = t * Math.PI * 1.4 - Math.PI / 2;
        el.style.setProperty('--ex', (Math.cos(ang) * 90 + t * 120).toFixed(0));
        el.style.setProperty('--ey', (Math.sin(ang) * 60 + 80).toFixed(0));
        el.style.setProperty('--er', (t * 10).toFixed(1));
      }
    });
  });

  const io = new IntersectionObserver(entries => {
    for (const e of entries) {
      if (!e.isIntersecting) continue;
      e.target.classList.add('in');
      if (e.target.id === 'perfStack') setTimeout(() => e.target.classList.add('open'), 350);
      e.target.querySelectorAll?.('[data-count]').forEach(countUp);
      io.unobserve(e.target);
    }
  }, { threshold: .18, rootMargin: '0px 0px -8% 0px' });
  document.querySelectorAll('.reveal, .reveal-explode, .reveal-stagger, .budget-bar').forEach(el => io.observe(el));

  function countUp(el) {
    const end = +el.dataset.count;
    if (reduce) { el.textContent = end; return; }
    const t0 = performance.now(), dur = 1300;
    (function tick(t) {
      const k = clamp((t - t0) / dur, 0, 1);
      el.textContent = Math.round(end * (1 - Math.pow(1 - k, 3)));
      if (k < 1) requestAnimationFrame(tick);
    })(t0);
  }

  /* ================= BOM filter ================= */
  const chips = [...document.querySelectorAll('.chip')];
  chips.forEach(c => c.addEventListener('click', () => {
    chips.forEach(x => x.classList.toggle('active', x === c));
    const f = c.dataset.f;
    document.querySelectorAll('.bom tbody tr').forEach(tr =>
      tr.classList.toggle('hide', f !== 'all' && tr.dataset.c !== f));
  }));

  /* ================= diagram tabs ================= */
  const tabs = [...document.querySelectorAll('.tab')];
  tabs.forEach(t => t.addEventListener('click', () => {
    tabs.forEach(x => x.classList.toggle('active', x === t));
    document.querySelectorAll('.tab-panel').forEach(p => p.classList.toggle('active', p.dataset.panel === t.dataset.tab));
  }));

  /* ================= lightbox ================= */
  const lb = document.getElementById('lightbox');
  const lbImg = lb.querySelector('img');
  document.addEventListener('click', e => {
    const img = e.target.closest('.zoomable img, .perf-stack img, .zoomable-img');
    if (img) { lb.classList.toggle('photo', !img.closest('.light')); lbImg.src = img.src; lbImg.alt = img.alt; lb.hidden = false; return; }
    if (e.target.closest('#lightbox')) lb.hidden = true;
  });
  addEventListener('keydown', e => { if (e.key === 'Escape') lb.hidden = true; });

  // the source link is a TODO until the team adds a repo URL
  document.querySelectorAll('a[aria-disabled="true"]').forEach(a => a.addEventListener('click', e => e.preventDefault()));
})();
