// The page: buttons, sticks, instruments, and the player for real flights.
(function () {
const K = globalThis.Kestrel, $ = id => document.getElementById(id), { clamp } = K, DEG = 180 / Math.PI, mix = (a, b, t) => a + (b - a) * t;
const view = new K.View($('scene')), NAMES = ['Front right', 'Rear left', 'Front left', 'Rear right'], calm = matchMedia('(prefers-reduced-motion: reduce)'), touch = matchMedia('(pointer: coarse)');
let tab = 'fly', onboard = false, dirty = true, quietAt = 0, last = 0, drawn = 0, sayTimer = 0, ticking = false;
const wake = () => { dirty = true; quietAt = performance.now() + 1500; if (!ticking) { ticking = true; last = performance.now(); requestAnimationFrame(frame); } };      // nothing runs at all while nothing moves
const say = (text, ms = 3500) => { const e = $('say'); e.textContent = text; e.classList.add('on'); clearTimeout(sayTimer); sayTimer = setTimeout(() => e.classList.remove('on'), ms); };
const mean = a => a.reduce((x, y) => x + y, 0) / a.length;
$('no3d').hidden = !!view.gl; $('slow').hidden = !view.soft;

// ---------- flying ----------
const opt = { water: 0, charge: 100, wind: 2, shift: 0, weak: 100, setup: 'now', pump: false, walk: 'still' };
let sim, pi, jet, who, swc = 0, trail = [];
const stick = { x1: 0, y1: 0, x2: 0, y2: 0 }, keys = new Set();
function settings() { return Object.assign({}, opt.setup === 'old' ? K.px4Before : K.px4, opt.setup === 'fix' ? K.px4Battery : {}); }
function start() {
  sim = new K.Sim({ settings: settings(), charge: opt.charge / 100, water: opt.water / 1000, wind: opt.wind, windFrom: 50, seed: 1 + Math.floor(Math.random() * 1e6), packShift: [-opt.shift / 100, 0] });
  who = who || new K.Person(2.6, 0.7); who.walk = opt.walk; pi = new K.Pi(sim.rng); jet = new K.Jet(sim.rng); trail = []; swc = 0; jump = true; sim.fc.onSay = say; live(); sim.run(1);   // a second on the ground, so the Pixhawk has seen the battery
  sim.pilot = s => {
    const k = (a, b) => (keys.has(a) ? 1 : 0) - (keys.has(b) ? 1 : 0), full = keys.has('shift') ? 1 : 0.65, st = s.fc.sticks, d = s.drone, to = (now, want) => now + clamp(want - now, -0.12, 0.12);
    st.throttle = to(st.throttle, clamp(stick.y1 + (d.onGround ? 1 : full) * k('w', 's'), -1, 1)); st.yaw = to(st.yaw, clamp(stick.x1 + full * k('d', 'a'), -1, 1));
    st.pitch = to(st.pitch, clamp(stick.y2 + full * k('arrowup', 'arrowdown'), -1, 1)); st.roll = to(st.roll, clamp(stick.x2 + full * k('arrowright', 'arrowleft'), -1, 1));
    who.step(0.02, d); pi.step(s.t, s, who); jet.step(0.02, d, pi.spray > 0, who);
    if (d.height() < 1.65 && d.n[0] > 100 && Math.hypot(who.p[0] - d.p[0], who.p[1] - d.p[1]) < 0.42) d.crash('it hit the person');
    if (s.n % 80 === 0 && !d.onGround) { trail.push([...d.p]); if (trail.length > 400) trail.shift(); }
  };
  buttons(); wake();
}
// Settings that can change while it flies.
function live() { sim.wind.set(opt.wind, 50); sim.drone.motorOk[3] = opt.weak / 100; pi.pump = opt.pump; who.walk = opt.walk; }
function flip(n) { swc = n; pi.use(n === 2 ? 'follow' : 'turret'); if (n === 0) sim.fc.setMode('POSITION'); else { pi.step(Math.max(sim.t, pi.next), sim, who); sim.fc.mode = 'POSITION'; sim.fc.setMode('OFFBOARD'); } buttons(); wake(); }
function arm() { if (sim.drone.crashed) { start(); return; } if (sim.fc.armed) { if (sim.fc.landed) sim.fc.disarm(); else say('Land first, or press Kill'); } else { sim.drone.powered = true; sim.fc.arm(); if (sim.fc.armed) say(touch.matches ? 'Armed. Hold the left stick up. Like the real one, it lifts off after a few seconds.' : 'Armed. Hold W. Like the real one, it lifts off after a few seconds.', 6000); } wake(); }
function buttons() {
  document.querySelectorAll('[data-swc]').forEach(b => b.setAttribute('aria-checked', String(+b.dataset.swc === swc))); document.querySelectorAll('[data-walk]').forEach(b => b.setAttribute('aria-checked', String(b.dataset.walk === opt.walk)));
  for (const [id, t] of [['Water', opt.water + ' ml'], ['Charge', opt.charge + '%'], ['Wind', opt.wind ? opt.wind + ' m/s' : 'none'], ['Shift', opt.shift ? opt.shift + ' cm' : 'no'], ['Weak', opt.weak === 100 ? 'healthy' : opt.weak + '% lift']]) { $('o' + id).textContent = t; const e = $(id.toLowerCase()); e.style.setProperty('--v', 100 * (e.value - e.min) / (e.max - e.min) + '%'); }
}

// ---------- real flights ----------
const NOTES = { 100: 'The battery ran empty in this one: 8.2 V at the end, then the motors faded.', 101: 'Full tank, and the battery had no strap. The weight crept about 8 mm to the right, as if the battery slid about 6 cm, so the rear-right motor worked harder. That alone does not flip the simulated drone, so the cause of the flip is still open.' };
let flight = null, T = 0, playing = false, speed = 1, twin = [], cache = {}, job = 0;
let wanted = null, higher = false;
const play = on => { playing = on; $('bPlay').innerHTML = on ? '<svg viewBox="0 0 20 20"><rect x="4" y="3" width="4.4" height="14" rx="1.2"/><rect x="11.6" y="3" width="4.4" height="14" rx="1.2"/></svg>' : '<svg viewBox="0 0 20 20"><path d="M6 3.6v12.8c0 .8.9 1.3 1.6.8l9.4-6.4c.6-.4.6-1.2 0-1.6L7.6 2.8C6.9 2.3 6 2.8 6 3.6z"/></svg>'; $('bPlay').setAttribute('aria-label', on ? 'Pause' : 'Play'); };
function load(n) {
  wanted = n; const go = () => { if (wanted !== n) return; flight = KestrelFlights[n]; const tip = tipped(flight), h = flight.pos[2]; flight.end = tip ? Math.min(flight.seconds, tip + 3) : flight.seconds;
    if (tip) for (let i = Math.ceil(tip * 10) + 1; i < h.length; i++) h[i] = Math.min(h[i], h[i - 1]);   // lying on its side, the Pixhawk's height drifts up; the drone stays down
    T = 0; jump = true; play(false); about(); fly(++job); wake(); };
  if (globalThis.KestrelFlights && KestrelFlights[n]) return go(); const s = document.createElement('script'); s.src = 'flights/' + n + '.js'; s.onload = go; s.onerror = () => { if (wanted === n) $('about').textContent = 'This flight could not be loaded.'; }; document.head.appendChild(s);
}
const tipped = f => { const i = f.att[0].findIndex((r, i) => Math.abs(r) > 500 || Math.abs(f.att[1][i]) > 500); return i < 0 ? null : i / 20; };
function about() {
  const f = flight, by = {}; f.modes.forEach(([t, m], i) => { const e = i + 1 < f.modes.length ? f.modes[i + 1][0] : f.seconds, d = Math.min(e, f.air[1]) - Math.max(t, f.air[0]); if (d > 0) by[m] = (by[m] || 0) + d; });
  const word = { STAB: 'by hand', ALTITUDE: 'in Altitude', POSITION: 'in Position', OFFBOARD: 'by the Pi', RETURN: 'in Return', HOLD: 'in Hold', LAND: 'landing' }, tip = tipped(f); f.hand = ((by.STAB || 0) + (by.ALTITUDE || 0) * 0.3) / (f.air[1] - f.air[0]) > 0.4;
  $('fAir').textContent = Math.round(f.air[1] - f.air[0]) + ' s'; $('fTop').textContent = f.top + ' m'; $('fRest').textContent = f.rest + ' V';
  $('about').textContent = `Flown ${Object.entries(by).filter(e => e[1] > 1).map(([m, s]) => `${word[m] || m} ${Math.round(s)} s`).join(', ')}.` + (tip ? ` Tipped over at ${tip.toFixed(0)} s.` : '') + (f.gps ? '' : ' No GPS back then, so both drones are drawn on the spot, side by side.') + (NOTES[f.n] ? ' ' + NOTES[f.n] : '');
}
function fly(id) {                        // fly the simulated twin once, in small steps so the page stays quick
  const f = flight; twin = cache[f.n] || []; for (const e of ['fReal', 'fSim', 'fNear']) $(e).textContent = '-'; $('matchSays').textContent = ''; if (cache[f.n]) return match(); const s = K.refly(f), out = twin;
  const more = () => {
    if (id !== job) return; const end = performance.now() + 10;
    while (performance.now() < end && s.t < f.seconds) { if (!s.drone.crashed) s.run(0.05); else { s.t += 0.05; } out.push({ p: [...s.drone.p], q: [...s.drone.q], u: [...s.fc.u], V: s.drone.battery.volts, A: s.drone.battery.current, n: [...s.drone.n] }); }
    if (s.t < f.seconds) setTimeout(more, 0); else { cache[f.n] = out; match(); } wake();
  }; more();
}
function twinAt(t) {                      // the twin is stored 20 times a second; this fills in between
  if (!twin.length) return null; const x = clamp(t * 20 - 1, 0, twin.length - 1), i = Math.floor(x), a = twin[i], b = twin[Math.min(twin.length - 1, i + 1)], k = x - i, go = n => a[n].map((v, j) => mix(v, b[n][j], k)), s = a.q.reduce((o, v, j) => o + v * b.q[j], 0) < 0 ? -1 : 1, q = a.q.map((v, j) => mix(v, s * b.q[j], k)), l = Math.hypot(...q);
  return { p: go('p'), q: q.map(v => v / l), u: go('u'), n: go('n'), V: mix(a.V, b.V, k) };
}
const shown = (f, u) => (f.set.PWM_MIN - 1000 + u * (f.set.PWM_MAX - f.set.PWM_MIN)) / 10;     // motor power as the speed controllers get it, %
function match() {
  const f = flight, a = f.air[0] + 1, b = Math.min(f.air[1] - 1, (tipped(f) || 1e9) - 0.5), h = [], r = [], s = []; for (let t = a; t < b; t += 0.1) { const L = K.logged(f, t), w = twinAt(t); h.push((-w.p[2] - K.drone.legs + L.p[2]) ** 2); r.push(mean(L.motors)); s.push(mean(w.u)); }
  $('fReal').textContent = shown(f, mean(r)).toFixed(1) + '%'; $('fSim').textContent = shown(f, mean(s)).toFixed(1) + '%'; $('fNear').textContent = Math.sqrt(mean(h)).toFixed(1) + ' m'; $('matchSays').textContent = f.hand ? 'This one was flown by hand. You were correcting the real drone, not the simulated one, so the two drift apart.' : ''; wake();
}
function chart() {
  const c = $('chart'), r = c.getBoundingClientRect(), k = Math.min(devicePixelRatio || 1, 2); if (!r.width || !flight) return; if (c.width !== Math.round(r.width * k)) { c.width = Math.round(r.width * k); c.height = Math.round(r.height * k); } const g = c.getContext('2d'), f = flight, L = 30, B = 17, E = 8, W = r.width, H = r.height; g.setTransform(k, 0, 0, k, 0, 0); g.clearRect(0, 0, W, H);
  const top = Math.max(1, f.top * 1.12), X = t => L + (W - L - E) * Math.min(t, f.end) / f.end, Y = h => H - B - (H - B - 8) * clamp(h, 0, top) / top, step = top > 20 ? 10 : top > 8 ? 5 : top > 3 ? 2 : 1; g.font = '11.5px "Segoe UI",system-ui,sans-serif'; g.fillStyle = '#a9b4be'; g.strokeStyle = 'rgba(255,255,255,.09)'; g.lineWidth = 1;
  for (let h = 0; h <= top; h += step) { const y = Math.round(Y(h)) + 0.5; g.beginPath(); g.moveTo(L, y); g.lineTo(W - E, y); g.stroke(); g.textAlign = 'right'; g.fillText(h + ' m', L - 6, y + 4); } g.textAlign = 'center'; const st = f.end > 90 ? 20 : f.end > 40 ? 10 : 5; for (let t = st; t < f.end - st * 0.25; t += st) g.fillText(t + ' s', X(t), H - 3);
  const line = (n, x, y, col, fill) => { if (n < 2) return; g.beginPath(); for (let i = 0; i < n; i++) g.lineTo(x(i), y(i)); g.lineJoin = 'round'; g.strokeStyle = col; g.lineWidth = 2; g.stroke(); if (fill) { g.lineTo(x(n - 1), Y(0)); g.lineTo(x(0), Y(0)); g.fillStyle = fill; g.fill(); } }, real = Math.min(f.pos[2].length, Math.floor(f.end * 10));
  line(real, i => X(i / 10), i => Y(f.pos[2][i] / 100), '#ff9a6b', 'rgba(255,154,107,.13)'); if ($('ghost').checked) line(Math.min(Math.ceil(twin.length / 4), Math.floor(f.end * 5)), i => X((i * 4 + 1) / 20), i => Y(-twin[i * 4].p[2] - K.drone.legs), '#74b8ff');
  g.fillStyle = '#fff'; g.fillRect(X(T) - 0.75, 4, 1.5, H - B - 4); g.beginPath(); g.arc(X(T), Y(-K.logged(f, T).p[2]), 4.5, 0, 7); g.fill(); chart.at = x => clamp((x - r.left - L) / (W - L - E), 0, 1) * f.end;
}

// ---------- instruments ----------
const RING = 2 * Math.PI * 24, SPOT = [[150, 34], [50, 100], [50, 34], [150, 100]];     // front at the top, seen from above
$('motors').innerHTML = [['M100 67 50 34M100 67 150 34', '#d8463a'], ['M100 67 50 100M100 67 150 100', '#dfe3e6']].map(([d, c]) => `<path d="${d}" stroke="${c}" stroke-width="7" stroke-linecap="round" opacity=".55"/>`).join('') + '<rect x="86" y="49" width="28" height="36" rx="7" fill="#3a434c"/><path d="M95 58l5-5 5 5" fill="none" stroke="#f3f6f8" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"/>' +
  SPOT.map(([x, y], i) => `<g transform="translate(${x} ${y})"><title>${NAMES[i]}</title><circle r="24" fill="#1a1f25"/><circle class="t" r="24"/><circle class="u" r="24" stroke-dasharray="0 999"/><circle class="w" r="18.5" stroke-dasharray="0 999"/><text y="5.3"></text></g>`).join('');
const RINGS = [...$('motors').querySelectorAll('g')].map(g => [g.querySelector('.u'), g.querySelector('.w'), g.querySelector('text')]), now = {};
const put = (id, text) => { if (now[id] !== text) { now[id] = text; $(id).textContent = text; } }, attr = (e, n, v) => { if (e.getAttribute(n) !== v) e.setAttribute(n, v); };
function motors(real, sim2, limit) {
  attr($('motors'), 'class', sim2 ? 'two' : ''); RINGS.forEach(([u, w, t], i) => { const v = Math.round(real[i] * 100), arc = (x, r) => x > 0.005 ? `${(x * RING * r / 24).toFixed(1)} 999` : '0 999'; attr(u, 'stroke-dasharray', arc(real[i], 24)); attr(u, 'opacity', v ? '1' : '0'); attr(u, 'class', v > limit ? 'u hot' : 'u'); attr(w, 'stroke-dasharray', arc(sim2 ? sim2[i] : 0, 18.5)); attr(w, 'opacity', sim2 && sim2[i] > 0.005 ? '1' : '0'); if (t.textContent !== String(v)) t.textContent = v; });
}
function bar(id, v, low, out) { const e = $('u' + id); e.style.transform = `scaleX(${clamp(v, 0, 1).toFixed(3)})`; e.className = v <= out ? 'out' : v <= low ? 'low' : ''; }
const state = (word, on, time) => { put('vMode', word); put('vTime', time); attr($('state'), 'data-on', on); };

// ---------- drawing ----------
const props = {}, spin = (who, n, dt) => { const a = props[who] = props[who] || [0.4, 1.9, 2.6, 0.9]; n.forEach((w, i) => { a[i] = (a[i] + (i > 1 ? 1 : -1) * (w < 45 ? w : mix(45, 9, clamp((w - 45) / 90, 0, 1))) * dt) % (2 * Math.PI); }); return a; };   // at full speed the blades seem to drift slowly, as in a video
let jump = true;                          // the first look at something goes straight there
const chase = (want, dt, rate) => {       // the view rests while the drone hovers, and comes along on a short lead when it leaves
  if (jump) { jump = false; view.look = [...want]; return; } const e = view.look, gap = Math.hypot(want[0] - e[0], want[1] - e[1], want[2] - e[2]), k = (1 - Math.exp(-dt * rate)) * Math.max(0, 1 - 0.035 * view.dist / (gap || 1)); if (k * gap > 0.0002) for (let i = 0; i < 3; i++) e[i] += (want[i] - e[i]) * k;
};
function tag(id, p, below) { const e = $(id); if (!p) { e.hidden = true; return; } const [x, y, z] = view.screen([p[0], p[1], p[2] + (below ? 0.23 : -0.17)]); e.hidden = z < 0.1; e.style.transform = `translate(${x.toFixed(1)}px,${y.toFixed(1)}px) translate(-50%,${below ? 0 : -100}%)`; }
function lens(text, box) {                // frame around the drone's own camera picture
  $('lens').hidden = !onboard; if (!onboard) return; const f = view.frame(), s = f.w / 640; Object.assign($('lens').style, { left: f.x + 'px', top: f.y + 'px', width: f.w + 'px', height: f.h + 'px' }); put('lensText', text);
  $('face').hidden = !box; if (box) Object.assign($('face').style, { transform: `translate(${(box.u - box.w / 2) * s}px,${(box.v - box.w * 0.65) * s}px)`, width: box.w * s + 'px', height: box.w * 1.3 * s + 'px' });
}
function drawFly(dt) {
  const d = sim.drone, D = K.drone, f = sim.fc, P = sim.P, wet = pi.spray > 0 && d.water > 0, tip = wet ? K.qrot(d.q, D.water.nozzle).map((x, i) => x + d.p[i]) : null; chase([mix(who.p[0], d.p[0], 0.75), mix(who.p[1], d.p[1], 0.75), d.p[2] * 0.8 - 0.1], dt, 4);
  if (onboard) view.onboard(d.p, d.q, D.camera.tiltDown / DEG); else view.orbit();
  view.shot({ drones: [{ p: d.p, q: d.q, n: d.n, spin: spin('real', d.n, dt), shift: d.packShift, water: d.water / D.water.full, unseen: onboard }], person: { p: who.p, facing: who.facing, eyes: d.p }, mats: [[0, 0]], drops: jet.drops, muzzle: tip, trail: onboard || !trail.length ? null : [...trail, d.p] });
  lens('What the Pi sees', pi.box); tag('tagR'); tag('tagS');
  const word = { POSITION: 'Position', OFFBOARD: 'Pi in control', HOLD: 'Hold', LAND: 'Landing' }, seen = f.gauge.soc === null ? 0 : f.gauge.soc; state(d.crashed ? 'Crashed' : f.armed ? word[f.mode] || f.mode : 'Off', d.crashed ? 'bad' : !f.armed ? 'no' : f.mode === 'OFFBOARD' ? 'pi' : 'yes', d.battery.volts.toFixed(1) + ' V');
  put('vH', Math.max(0, d.height()).toFixed(1)); put('vV', Math.hypot(d.v[0], d.v[1]).toFixed(1)); put('vD', Math.hypot(who.p[0] - d.p[0], who.p[1] - d.p[1]).toFixed(1)); put('vShow', Math.round(seen * 100) + '%'); bar('Show', seen, P.BAT_LOW_THR, P.BAT_CRIT_THR); put('vLeft', Math.round(d.battery.soc * 100) + '%'); bar('Left', d.battery.soc, 0.2, 0.1); $('rWater').hidden = !opt.water; const h = jet.hits, all = h.face + h.body + h.miss; put('vWater', Math.round(d.water * 1000) + ' ml' + (all > 20 ? `, ${Math.round(100 * (h.face + h.body) / all)}% hits` : '')); bar('Water', d.water / D.water.full, 0, 0);
  motors(f.armed && !d.crashed ? f.u : [0, 0, 0, 0], null, 97); put('piSays', `Pi: ${pi.status}${pi.range ? `, ${pi.range.toFixed(1)} m` : ''}`); attr($('piSays'), 'data-on', wet ? 'wet' : pi.box ? 'yes' : 'no');
  put('bArm', d.crashed ? 'Try again' : f.armed ? 'Disarm' : 'Arm'); $('bKill').disabled = !f.armed; const s = f.sticks; knob('s1', s.yaw, s.throttle); knob('s2', s.roll, s.pitch);
}
function drawReal(dt) {
  const f = flight; if (!f) { view.orbit(); view.shot({}); return; } const L = K.logged(f, T), w = $('ghost').checked ? twinAt(T) : null, off = f.gps ? 0 : 0.55, base = -K.drone.legs;
  const P = [f.gps ? L.p[0] : 0, f.gps ? L.p[1] : -off, Math.min(0, L.p[2]) + base], q = K.fromEuler(...L.att), Q = w && [f.gps ? w.p[0] : 0, f.gps ? w.p[1] : off, w.p[2]], gap = Q ? Math.hypot(Q[0] - P[0], Q[1] - P[1], Q[2] - P[2]) : 0; const both = 0.5 * clamp(1.5 - gap / 2, 0, 1); chase(Q ? P.map((x, i) => mix(x, Q[i], both)) : P, dt, playing ? 5 : 16);     // between the two while they are close, on the real one when they part
  if (onboard) view.onboard(P, q, K.drone.camera.tiltDown / DEG); else view.orbit(); const A = [], n = L.motors.map(m => m > 0.02 ? 150 + 460 * m : 0), step = playing ? dt * speed : 0;
  if (f.gps && !onboard) { for (let i = Math.max(0, Math.floor(T * 10) - 200); i <= T * 10 && i < f.pos[0].length; i++) A.push([f.pos[0][i] / 100, f.pos[1][i] / 100, Math.min(0, -f.pos[2][i] / 100) + base]); A.push(P); }
  const drones = [{ p: P, q, n, spin: spin('real', n, step), water: f.n === 101 ? 1 : 0, unseen: onboard }]; if (Q) drones.push({ p: Q, q: w.q, n: w.n, spin: spin('twin', w.n, step), ghost: true, unseen: onboard && gap < 0.7 }); view.shot({ drones, mats: f.gps ? [[f.pos[0][0] / 100, f.pos[1][0] / 100]] : Q ? [[0, -off], [0, off]] : [[0, -off]], trail: A });
  lens("The camera's view in this flight. The field itself is made up."); const over = Q && !onboard, close = over && Math.hypot(Q[0] - P[0], Q[1] - P[1]) < 0.9; if (close && Math.abs(Q[2] - P[2]) > 0.06) higher = P[2] < Q[2]; tag('tagR', over && P, close && !higher); tag('tagS', over && Q, close && higher);      // the higher one has its name on top, the lower one underneath
  const word = { STAB: 'Stabilized', ALTITUDE: 'Altitude', POSITION: 'Position', OFFBOARD: 'Pi in control', HOLD: 'Hold', RETURN: 'Return', LAND: 'Land' }, t = L.sticks; state(word[L.mode] || L.mode, L.mode === 'OFFBOARD' ? 'pi' : 'yes', T.toFixed(1) + ' s');
  attr($('nReal'), 'class', w ? '' : 'alone'); put('rH', Math.max(0, -L.p[2]).toFixed(1) + ' m'); put('rB', L.volts.toFixed(1) + ' V'); put('rM', shown(f, mean(L.motors)).toFixed(0) + '%'); if (w) { put('sH', Math.max(0, -w.p[2] + base).toFixed(1) + ' m'); put('sB', w.V.toFixed(1) + ' V'); put('sM', shown(f, mean(w.u)).toFixed(0) + '%'); }
  motors(L.motors, w && w.u, 95); $('p1').style.transform = `translate(${t.yaw * 18}px,${-t.throttle * 18}px)`; $('p2').style.transform = `translate(${t.roll * 18}px,${-t.pitch * 18}px)`; chart();
}
const FAST = view.soft ? 30 : 12;         // ms between pictures: 60 a second with a graphics card, 30 when the processor has to draw
function frame(now) {
  if (now - drawn < FAST) { requestAnimationFrame(frame); return; } const dt = clamp((now - last) / 1000, 0, 0.1); last = drawn = now;
  let busy = dirty || now < quietAt;
  if (glide(dt)) busy = true;
  if (tab === 'fly') { if (sim.fc.armed || !sim.drone.onGround || who.walk !== 'still' || keys.size || jet.drops.length) busy = true; if (busy) { sim.drone.crashed ? settle(dt) : sim.run(dt); view.walk(who, dt); } }
  else if (playing) { busy = true; T += dt * speed; if (T >= flight.end) { T = flight.end; play(false); } }
  ticking = busy; if (!busy) return; requestAnimationFrame(frame); dirty = false; draw(dt);
}
const draw = dt => (tab === 'fly' ? drawFly : drawReal)(dt);
function settle(dt) { const end = sim.n + Math.round(dt * K.HZ); if (!sim.told) { sim.told = true; say('Crashed: ' + sim.drone.crashWhy); } while (sim.n < end) sim.step(); }   // let it fall and come to rest

// ---------- looking around: the view follows the finger, then glides on a little ----------
const cv = $('scene'), held = new Map(), turn = { az: 0, el: 0 }; let pinch = 0, path = []; view.goal = view.dist;     // goal: the distance the zoom is heading for
const lift = v => clamp(v, -0.12, 1.5), near = v => clamp(v, 0.7, 40);
function glide(dt) {
  let on = false; if (!held.size && Math.hypot(turn.az, turn.el) > 0.02) { view.az += turn.az * dt; view.el = lift(view.el + turn.el * dt); const k = Math.exp(-dt * 5.5); turn.az *= k; turn.el *= k; on = true; }
  if (Math.abs(view.goal / view.dist - 1) > 0.002) { view.dist *= (view.goal / view.dist) ** (calm.matches ? 1 : 1 - Math.exp(-dt * 13)); on = true; } return on;
}
cv.onpointerdown = e => { cv.setPointerCapture(e.pointerId); held.set(e.pointerId, [e.clientX, e.clientY]); turn.az = turn.el = 0; path = []; }; cv.onpointerup = cv.onpointercancel = e => { held.delete(e.pointerId); pinch = 0; const a = path[0], t = a ? (e.timeStamp - a[0]) / 1000 : 0; if (!held.size && t > 0.01 && e.timeStamp - path[path.length - 1][0] < 60 && !calm.matches) { turn.az = clamp((view.az - a[1]) / t, -4, 4); turn.el = clamp((view.el - a[2]) / t, -3, 3); } wake(); };
cv.onpointermove = e => {
  const p = held.get(e.pointerId); if (!p) return; const dx = e.clientX - p[0], dy = e.clientY - p[1]; held.set(e.pointerId, [e.clientX, e.clientY]);
  if (held.size > 1) { const [a, b] = [...held.values()], d = Math.hypot(a[0] - b[0], a[1] - b[1]); if (pinch) { view.goal = near(view.goal * pinch / d); view.dist = view.goal; } pinch = d; path = []; } else { view.az += dx * 0.007; view.el = lift(view.el + dy * 0.006); path.push([e.timeStamp, view.az, view.el]); while (path.length > 1 && e.timeStamp - path[0][0] > 90) path.shift(); } wake();
};
cv.addEventListener('wheel', e => { e.preventDefault(); view.goal = near(view.goal * Math.exp(clamp(e.deltaY, -150, 150) * (e.ctrlKey ? 0.01 : 0.002))); wake(); }, { passive: false });

// ---------- input ----------
function show(t) {
  tab = t; $('say').classList.remove('on'); const real = t === 'real'; attr($('tFly'), 'aria-pressed', String(!real)); attr($('tReal'), 'aria-pressed', String(real)); for (const id of ['flyBox', 'nFly', 's1', 's2']) $(id).hidden = real; for (const id of ['realBox', 'nReal', 'play', 'pads']) $(id).hidden = !real;
  keys.clear(); jump = true; if (real && !flight) load($('pick').value); view.dist = view.goal = real ? 2.6 : 4.2; layout();
}
$('tFly').onclick = () => show('fly'); $('tReal').onclick = () => show('real');
$('bView').onclick = () => { onboard = !onboard; attr($('bView'), 'aria-pressed', String(onboard)); layout(); };
$('bArm').onclick = arm; $('bReset').onclick = start; $('bKill').onclick = () => { sim.drone.powered = false; sim.fc.disarm('Kill: motors off'); wake(); };
document.querySelectorAll('[data-swc]').forEach(b => b.onclick = () => flip(+b.dataset.swc)); document.querySelectorAll('[data-walk]').forEach(b => b.onclick = () => { opt.walk = b.dataset.walk; live(); buttons(); wake(); });
for (const id of ['water', 'charge', 'wind', 'shift', 'weak']) { $(id).value = opt[id]; $(id).oninput = () => { opt[id] = +$(id).value; if (id === 'wind' || id === 'weak') live(); else if (!sim.fc.armed) start(); else if (id === 'water') { sim.drone.water = opt.water / 1000; sim.drone.balance(); } else say('Takes effect when you start over'); buttons(); wake(); }; }
$('setup').onchange = () => { opt.setup = $('setup').value; if (sim.fc.armed) say('Takes effect when you start over'); else start(); }; $('pump').onchange = () => { opt.pump = $('pump').checked; live(); wake(); };
addEventListener('keydown', e => {
  if (/^(INPUT|SELECT)$/.test(e.target.tagName) && e.target.type !== 'checkbox') return; const k = e.key.toLowerCase(), own = /^(BUTTON|SUMMARY|INPUT)$/.test(e.target.tagName);
  if (tab === 'real') { if (k === ' ' && !own) { e.preventDefault(); $('bPlay').click(); } if (k === 'arrowright' || k === 'arrowleft') { T = clamp(T + (k === 'arrowright' ? 1 : -1), 0, flight ? flight.end : 0); wake(); } return; }
  if (['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright', 'shift'].includes(k)) { keys.add(k); if (k !== 'shift') e.preventDefault(); wake(); } else if (e.repeat) return; else if (k === ' ') { if (!own) { e.preventDefault(); arm(); } } else if ('123'.includes(k)) flip(+k - 1); else if (k === 'r') start();
});
addEventListener('keyup', e => keys.delete(e.key.toLowerCase())); addEventListener('blur', () => keys.clear());
const PADS = {}, knob = (id, a, b) => { const p = PADS[id]; if (p.on) return; const t = `translate(${(a * p.r).toFixed(1)}px,${(-b * p.r).toFixed(1)}px)`; if (p.t !== t) { p.t = t; p.i.style.transform = t; } };
for (const [id, x, y] of [['s1', 'x1', 'y1'], ['s2', 'x2', 'y2']]) {
  const s = $(id), p = PADS[id] = { i: s.querySelector('i'), r: 40, on: false }, set = (a, b) => { stick[x] = a; stick[y] = b; p.t = ''; p.i.style.transform = `translate(${a * p.r}px,${-b * p.r}px)`; wake(); };
  const move = e => { const r = s.getBoundingClientRect(); p.r = r.width * 0.29; let a = (e.clientX - r.left - r.width / 2) / p.r, b = -(e.clientY - r.top - r.height / 2) / p.r; const L = Math.hypot(a, b); if (L > 1) { a /= L; b /= L; } set(a, b); };
  s.onpointerdown = e => { s.setPointerCapture(e.pointerId); p.on = true; move(e); }; s.onpointermove = e => { if (p.on) move(e); }; s.onpointerup = s.onpointercancel = () => { p.on = false; stick[x] = stick[y] = 0; wake(); };     // let go: the knob goes back as the drone's own stick values do
}
$('bPlay').onclick = () => { if (!flight) return; if (T >= flight.end - 0.05) T = 0; else if (!playing && T === 0) T = Math.max(0, flight.air[0] - 1.5); play(!playing); wake(); };
$('bSpeed').onclick = () => { speed = speed === 1 ? 2 : speed === 2 ? 4 : speed === 4 ? 0.25 : 1; $('bSpeed').textContent = speed + 'x'; }; $('ghost').onchange = wake;
const ch = $('chart'), scrub = e => { if (chart.at) { T = chart.at(e.clientX); wake(); } }; ch.onpointerdown = e => { ch.setPointerCapture(e.pointerId); ch.on = true; scrub(e); }; ch.onpointermove = e => { if (ch.on) scrub(e); }; ch.onpointerup = ch.onpointercancel = () => { ch.on = false; };
const pick = $('pick'); for (const n of KestrelFlightList) pick.add(new Option('Log ' + n, n)); pick.value = KestrelFlightList.includes('96') ? '96' : KestrelFlightList[0]; pick.onchange = () => load(pick.value);

// ---------- phones: the controls are a sheet that slides up ----------
const sheet = $('side'), grab = $('grab'); let open = false, drag = null, peek = 150;
const slide = (y, ms) => { sheet.style.transition = ms && !calm.matches ? `transform ${ms}ms cubic-bezier(.22,.9,.3,1)` : 'none'; sheet.style.transform = y === null ? '' : `translateY(${y}px)`; }, shut = () => sheet.offsetHeight - peek;
function setOpen(o, ms = 360) { open = o; attr(grab, 'aria-expanded', String(o)); sheet.classList.toggle('open', o); if (!o) sheet.scrollTop = 0; slide(o ? 0 : shut(), ms); }
grab.onpointerdown = e => { grab.setPointerCapture(e.pointerId); const y = new DOMMatrix(getComputedStyle(sheet).transform).m42; drag = { at: e.clientY, y, from: y, path: [[e.timeStamp, e.clientY]] }; slide(y, 0); };
grab.onpointermove = e => { if (!drag) return; const y = drag.from + e.clientY - drag.at; drag.y = y < 0 ? y * 60 / (60 - y) : y; slide(drag.y, 0); drag.path.push([e.timeStamp, e.clientY]); while (drag.path.length > 1 && e.timeStamp - drag.path[0][0] > 90) drag.path.shift(); };
grab.onpointerup = grab.onpointercancel = e => { if (!drag) return; const d = drag, a = d.path[0], t = (e.timeStamp - a[0]) / 1000, v = t > 0.01 ? (e.clientY - a[1]) / t : 0; drag = null; grab.dragged = Math.abs(e.clientY - d.at) > 6; if (grab.dragged) setOpen(d.y + v * 0.2 < shut() / 2); };
grab.onclick = () => { if (grab.dragged) grab.dragged = false; else setOpen(!open); };

// Keep the drone in the middle of the part that no panel covers.
function layout() {
  const phone = innerWidth <= 760 && innerHeight > 430, box = id => $(id).getBoundingClientRect();
  if (phone) { peek = Math.round(box(tab === 'fly' ? 'piSays' : 'pick').bottom - box('side').top + (tab === 'fly' ? 14 : 8) + parseFloat(getComputedStyle(sheet).paddingBottom) - 18); document.documentElement.style.setProperty('--peek', peek + 'px'); if (!drag) setOpen(open, 0); } else slide(null, 0);
  view.resize(); const n = box('nums'), low = tab === 'real' ? box('play').top : onboard ? box('s1').top : phone ? box('s1').top + 45 : view.H;
  if (phone) view.room(0, n.bottom, view.W, low); else view.room(n.right, onboard ? box('top').bottom : 0, box('side').left, low); wake(); if (sim) draw(0);
}
addEventListener('resize', layout); if (globalThis.ResizeObserver) { const o = new ResizeObserver(layout); for (const id of ['nums', 'side', 'play']) o.observe($(id)); } document.addEventListener('visibilitychange', wake); cv.addEventListener('webglcontextrestored', layout);
globalThis.KestrelApp = { view, get sim() { return sim; }, get pi() { return pi; }, get T() { return T; }, set T(t) { T = t; wake(); }, show, load };
play(false); start(); show('fly'); say(touch.matches ? 'Press Arm, then push the left stick up' : 'Press Arm, then hold W to take off', 6000);
})();
