// The page: buttons, sticks, instruments, and the player for real flights.
(function () {
const K = globalThis.Kestrel, $ = id => document.getElementById(id), { clamp } = K, DEG = 180 / Math.PI;
const view = new K.View($('scene')), NAMES = ['Front right', 'Rear left', 'Front left', 'Rear right'];
let tab = 'fly', onboard = false, dirty = true, quietAt = 0, last = 0, drawn = 0, sayTimer = 0;
const wake = () => { dirty = true; quietAt = performance.now() + 1500; };
const say = text => { const e = $('say'); e.textContent = text; e.classList.add('on'); clearTimeout(sayTimer); sayTimer = setTimeout(() => e.classList.remove('on'), 3500); };
const mean = a => a.reduce((x, y) => x + y, 0) / a.length;

// ---------- flying ----------
const opt = { water: 0, charge: 100, wind: 2, shift: 0, weak: 100, setup: 'now', pump: false, walk: 'still' };
let sim, pi, jet, who, swc = 0, trail = [];
const stick = { x1: 0, y1: 0, x2: 0, y2: 0 }, keys = new Set();
function settings() { return Object.assign({}, opt.setup === 'old' ? K.px4Before : K.px4, opt.setup === 'fix' ? K.px4Battery : {}); }
function start() {
  sim = new K.Sim({ settings: settings(), charge: opt.charge / 100, water: opt.water / 1000, wind: opt.wind, windFrom: 50, seed: 1 + Math.floor(Math.random() * 1e6), packShift: [-opt.shift / 100, 0] });
  who = who || new K.Person(2.6, 0.7); who.walk = opt.walk; pi = new K.Pi(sim.rng); jet = new K.Jet(sim.rng); trail = []; swc = 0; sim.fc.onSay = say; live(); sim.run(1);   // a second on the ground, so the Pixhawk has seen the battery
  sim.pilot = s => {
    const k = (a, b) => (keys.has(a) ? 1 : 0) - (keys.has(b) ? 1 : 0), full = keys.has('shift') ? 1 : 0.65, st = s.fc.sticks, to = (now, want) => now + clamp(want - now, -0.12, 0.12);
    st.throttle = to(st.throttle, clamp(stick.y1 + full * k('w', 's'), -1, 1)); st.yaw = to(st.yaw, clamp(stick.x1 + full * k('d', 'a'), -1, 1));
    st.pitch = to(st.pitch, clamp(stick.y2 + full * k('arrowup', 'arrowdown'), -1, 1)); st.roll = to(st.roll, clamp(stick.x2 + full * k('arrowright', 'arrowleft'), -1, 1));
    who.step(0.02, s.drone); pi.step(s.t, s, who); jet.step(0.02, s.drone, pi.spray > 0, who);
    if (s.n % 160 === 0 && !s.drone.onGround) { trail.push([...s.drone.p]); if (trail.length > 300) trail.shift(); }
  };
  buttons(); wake();
}
// Settings that can change while it flies.
function live() { sim.wind.set(opt.wind, 50); sim.drone.motorOk[3] = opt.weak / 100; pi.pump = opt.pump; who.walk = opt.walk; }
function flip(n) { swc = n; pi.use(n === 2 ? 'follow' : 'turret'); if (n === 0) sim.fc.setMode('POSITION'); else { pi.step(Math.max(sim.t, pi.next), sim, who); sim.fc.mode = 'POSITION'; sim.fc.setMode('OFFBOARD'); } buttons(); wake(); }
function arm() { if (sim.drone.crashed) { start(); return; } if (sim.fc.armed) { if (sim.fc.landed) sim.fc.disarm(); else say('Land first, or press Kill'); } else { sim.drone.powered = true; sim.fc.arm(); if (sim.fc.armed) say('Armed. Push up to take off.'); } wake(); }
function buttons() {
  document.querySelectorAll('[data-swc]').forEach(b => b.setAttribute('aria-checked', String(+b.dataset.swc === swc))); document.querySelectorAll('[data-walk]').forEach(b => b.setAttribute('aria-checked', String(b.dataset.walk === opt.walk)));
  for (const [id, t] of [['Water', opt.water + ' ml'], ['Charge', opt.charge + '%'], ['Wind', opt.wind ? opt.wind + ' m/s' : 'none'], ['Shift', opt.shift ? opt.shift + ' cm' : 'no'], ['Weak', opt.weak === 100 ? 'healthy' : opt.weak + '% lift']]) $('o' + id).textContent = t;
}

// ---------- real flights ----------
const NOTES = { 100: 'The battery ran empty in this one: 8.2 V at the end, then the motors faded.', 101: 'Full tank, and the battery had no strap. The weight crept about 8 mm to the right, as if the battery slid about 6 cm, so the rear-right motor worked harder. That alone does not flip the simulated drone, so the cause of the flip is still open.' };
let flight = null, T = 0, playing = false, speed = 1, twin = [], cache = {}, job = 0;
let wanted = null;
function load(n) {
  wanted = n; const go = () => { if (wanted !== n) return; flight = KestrelFlights[n]; const tip = tipped(flight), h = flight.pos[2]; flight.end = tip ? Math.min(flight.seconds, tip + 3) : flight.seconds;
    if (tip) for (let i = Math.ceil(tip * 10) + 1; i < h.length; i++) h[i] = Math.min(h[i], h[i - 1]);   // lying on its side, the Pixhawk's height drifts up; the drone stays down
     T = 0; playing = false; $('bPlay').textContent = 'Play'; about(); fly(++job); wake(); };
  if (globalThis.KestrelFlights && KestrelFlights[n]) return go(); const s = document.createElement('script'); s.src = 'flights/' + n + '.js'; s.onload = go; s.onerror = () => { if (wanted === n) $('about').textContent = 'This flight could not be loaded.'; }; document.head.appendChild(s);
}
const tipped = f => { const i = f.att[0].findIndex((r, i) => Math.abs(r) > 500 || Math.abs(f.att[1][i]) > 500); return i < 0 ? null : i / 20; };
function about() {
  const f = flight, by = {}; f.modes.forEach(([t, m], i) => { const e = i + 1 < f.modes.length ? f.modes[i + 1][0] : f.seconds, d = Math.min(e, f.air[1]) - Math.max(t, f.air[0]); if (d > 0) by[m] = (by[m] || 0) + d; });
  const word = { STAB: 'by hand', ALTITUDE: 'Altitude', POSITION: 'Position', OFFBOARD: 'by the Pi', RETURN: 'Return', HOLD: 'Hold', LAND: 'Land' }, tip = tipped(f); f.hand = ((by.STAB || 0) + (by.ALTITUDE || 0) * 0.3) / (f.air[1] - f.air[0]) > 0.4;
  $('about').textContent = `${Math.round(f.air[1] - f.air[0])} s in the air, up to ${f.top} m. Flown ${Object.entries(by).filter(e => e[1] > 1).map(([m, s]) => `${word[m] || m} ${Math.round(s)} s`).join(', ')}. Battery ${f.rest} V before take-off.` + (tip ? ` Tipped over at ${tip.toFixed(0)} s.` : '') + (f.gps ? '' : ' No GPS back then, so both drones are drawn on the spot, side by side.') + (NOTES[f.n] ? ' ' + NOTES[f.n] : '');
}
function fly(id) {                        // fly the simulated twin once, in small steps so the page stays quick
  const f = flight; twin = cache[f.n] || []; $('match').textContent = ''; if (cache[f.n]) return match(); const s = K.refly(f), out = twin;
  const more = () => {
    if (id !== job) return; const end = performance.now() + 14;
    while (performance.now() < end && s.t < f.seconds) { if (!s.drone.crashed) s.run(0.05); else { s.t += 0.05; } out.push({ p: [...s.drone.p], q: [...s.drone.q], u: [...s.fc.u], V: s.drone.battery.volts, A: s.drone.battery.current, n: [...s.drone.n] }); }
    if (s.t < f.seconds) setTimeout(more, 0); else { cache[f.n] = out; match(); } wake();
  }; more();
}
function match() {
  const f = flight, a = f.air[0] + 1, b = Math.min(f.air[1] - 1, (tipped(f) || 1e9) - 0.5), h = [], r = [], s = []; for (let t = a; t < b; t += 0.1) { const L = K.logged(f, t), w = twin[Math.min(twin.length - 1, Math.round(t * 20))]; if (!w) continue; h.push((-w.p[2] - K.drone.legs + L.p[2]) ** 2); r.push(mean(L.motors)); s.push(mean(w.u)); }
  const pc = u => ((f.set.PWM_MIN - 1000 + u * (f.set.PWM_MAX - f.set.PWM_MIN)) / 10).toFixed(1);
  $('match').textContent = `Average motor power: real ${pc(mean(r))}%, simulated ${pc(mean(s))}%. Height usually within ${Math.sqrt(mean(h)).toFixed(1)} m.` + (f.hand ? ' This one was flown by hand. You were correcting the real drone, not the simulated one, so the two drift apart.' : '');
  wake();
}
function chart() {
  const c = $('chart'), r = c.getBoundingClientRect(), k = Math.min(devicePixelRatio || 1, 2); if (!r.width || !flight) return; c.width = r.width * k; c.height = r.height * k; const g = c.getContext('2d'), f = flight, L = 26, B = 15, W = r.width, H = r.height; g.scale(k, k);
  const top = Math.max(1, f.top * 1.15), X = t => L + (W - L - 4) * Math.min(t, f.end) / f.end, Y = h => H - B - (H - B - 6) * clamp(h, 0, top) / top, step = top > 20 ? 10 : top > 8 ? 5 : top > 3 ? 2 : 1; g.font = '11px system-ui, sans-serif'; g.fillStyle = '#5b6672'; g.strokeStyle = '#e1e5e8'; g.lineWidth = 1;
  for (let h = 0; h <= top; h += step) { g.beginPath(); g.moveTo(L, Y(h)); g.lineTo(W - 4, Y(h)); g.stroke(); g.textAlign = 'right'; g.fillText(h + ' m', L - 3, Y(h) + 4); } g.textAlign = 'center'; const st = f.end > 50 ? 20 : 10; for (let t = st; t < f.end - 2; t += st) g.fillText(t + ' s', X(t), H - 3);
  const line = (n, x, y, col) => { g.strokeStyle = col; g.lineWidth = 2; g.beginPath(); for (let i = 0; i < n; i++) { if (i) g.lineTo(x(i), y(i)); else g.moveTo(x(i), y(i)); } g.stroke(); };
  if ($('ghost').checked) line(Math.min(Math.ceil(twin.length / 4), Math.floor(f.end * 5)), i => X(i / 5), i => Y(-twin[i * 4].p[2] - K.drone.legs), '#1f6fd1'); line(Math.min(f.pos[2].length, Math.floor(f.end * 10)), i => X(i / 10), i => Y(f.pos[2][i] / 100), '#c4491d');
  g.strokeStyle = '#1b232c'; g.lineWidth = 1.5; g.beginPath(); g.moveTo(X(T), 2); g.lineTo(X(T), H - B); g.stroke(); chart.at = x => clamp((x - r.left - L) / (W - L - 4), 0, 1) * f.end;
}

// ---------- instruments ----------
let cells = null, cellsFor = '';
function nums(rows, motors, limit) {      // rows: [name, text, text 2]
  const key = tab + rows.map(r => r[0] + r.length).join(); if (key !== cellsFor) { cellsFor = key; $('nums').innerHTML = rows.map(r => `<div class="n"><span>${r[0]}</span><b></b></div>`).join('') + '<div id="motors">' + [2, 0, 1, 3].map(i => `<div class="m">${NAMES[i]}<em></em><i><u></u></i></div>`).join('') + '</div>'; cells = [...$('nums').querySelectorAll('b')]; }
  rows.forEach((r, i) => { const h = r[2] === undefined ? r[1] : `<span class="r">${r[1]}</span> <span class="s">${r[2]}</span>`; if (cells[i].innerHTML !== h) cells[i].innerHTML = h; });
  [2, 0, 1, 3].forEach((m, i) => { const d = $('motors').children[i], v = Math.round(motors[m] * 100), u = d.querySelector('u'); d.querySelector('em').textContent = v + '%'; u.style.width = v + '%'; u.className = v > limit ? 'hot' : ''; });
}

// ---------- drawing ----------
function drawFly() {
  const d = sim.drone, D = K.drone; const e = view.look, k = 0.12; for (let i = 0; i < 3; i++) e[i] += ((i < 2 ? d.p[i] * 0.75 + who.p[i] * 0.25 : d.p[i] * 0.8 - 0.1) - e[i]) * k;
  if (onboard) view.onboard(d.p, d.q, D.camera.tiltDown / DEG); else view.orbit(); view.begin(); view.shadow([who.p[0], who.p[1], 0], 0.3); if (trail.length > 1 && !onboard) view.line(trail, 'rgba(196,73,29,.55)', 1.6);
  view.mesh(K.person, [who.p[0], who.p[1], 0], K.fromEuler(0, 0, who.facing)); if (!onboard) view.drone(d.p, d.q, d.n); view.flush(); view.water(jet.drops);
  if (onboard) view.matte('What the Pi sees'); if (onboard && pi.box) { const g = view.g, s = view.frame().w / 640, b = pi.box; g.strokeStyle = '#1ea34a'; g.lineWidth = 2; g.strokeRect(view.cx + (b.u - 320 - b.w / 2) * s, view.cy + (b.v - 240 - b.w * 0.65) * s, b.w * s, b.w * 1.3 * s); }
  const f = sim.fc, u = f.armed ? f.u : [0, 0, 0, 0], word = { POSITION: 'Position', OFFBOARD: 'Pi in control', HOLD: 'Hold', LAND: 'Landing' };
  nums([['Mode', d.crashed ? 'Crashed' : f.armed ? word[f.mode] || f.mode : 'Off'], ['Height', Math.max(0, d.height()).toFixed(1) + ' m'], ['Speed', Math.hypot(d.v[0], d.v[1]).toFixed(1) + ' m/s'], ['To the person', Math.hypot(who.p[0] - d.p[0], who.p[1] - d.p[1]).toFixed(1) + ' m'], ['Battery', d.battery.volts.toFixed(1) + ' V'], ['Really left', Math.round(d.battery.soc * 100) + '%'], ['Pixhawk shows', f.gauge.soc === null ? '-' : Math.round(f.gauge.soc * 100) + '%'], ['Water', Math.round(d.water * 1000) + ' ml']], u, 97);
  const h = jet.hits, all = h.face + h.body + h.miss; $('piSays').textContent = `Pi: ${pi.status}${pi.range ? `, ${pi.range.toFixed(1)} m` : ''}.` + (all > 20 ? ` ${Math.round(100 * (h.face + h.body) / all)}% of the water hits.` : ''); $('bArm').textContent = d.crashed ? 'Try again' : f.armed ? 'Disarm' : 'Arm';
}
function drawReal() {
  const f = flight; if (!f) { view.orbit(); view.begin(); return; } const L = K.logged(f, T), w = $('ghost').checked ? twin[Math.min(twin.length - 1, Math.round(T * 20))] : null, off = f.gps ? 0 : 0.55, base = -K.drone.legs;
  const P = [f.gps ? L.p[0] : 0, f.gps ? L.p[1] : -off, Math.min(0, L.p[2]) + base], q = K.fromEuler(...L.att), Q = w && [f.gps ? w.p[0] : 0, f.gps ? w.p[1] : off, w.p[2]], e = view.look;
  const near = Q && Math.hypot(Q[0] - P[0], Q[1] - P[1], Q[2] - P[2]) < 6, want = near ? [0, 1, 2].map(i => (P[i] + Q[i]) / 2) : P; for (let i = 0; i < 3; i++) e[i] += (want[i] - e[i]) * (playing ? 0.15 : 0.5);
  if (onboard) view.onboard(P, q, 11 / DEG); else view.orbit(); view.begin(); const n = L.motors.map(m => m > 0.02 ? 150 + 460 * m : 0);
  if (f.gps && !onboard) { const A = []; for (let i = Math.max(0, Math.floor(T * 10) - 200); i <= T * 10 && i < f.pos[0].length; i += 2) A.push([f.pos[0][i] / 100, f.pos[1][i] / 100, Math.min(0, -f.pos[2][i] / 100) + base]); view.line(A, 'rgba(196,73,29,.55)', 1.6); }
  if (Q) view.drone(Q, w.q, w.n, { tint: [58, 128, 220], alpha: 0.5 }); if (!onboard) view.drone(P, q, n); view.flush(); if (onboard) view.matte('What the camera would have seen, without people or trees'); if (Q && !onboard) { view.label([Q[0], Q[1], Q[2] - 0.12], 'Simulated', '#1f6fd1'); view.label([P[0], P[1], P[2] - 0.12 - (f.gps && Math.hypot(Q[0] - P[0], Q[1] - P[1]) < 0.5 ? 0.16 : 0)], 'Real', '#c4491d'); }
  const word = { STAB: 'Stabilized', ALTITUDE: 'Altitude', POSITION: 'Position', OFFBOARD: 'Pi in control', HOLD: 'Hold', RETURN: 'Return', LAND: 'Land' }, two = (a, b) => w ? [a, b] : [a], t = L.sticks;
  nums([['Time', T.toFixed(1) + ' s'], ['Mode', word[L.mode] || L.mode], ['Height, m', ...two(Math.max(0, -L.p[2]).toFixed(1), w && Math.max(0, -w.p[2] + base).toFixed(1))], ['Battery, V', ...two(L.volts.toFixed(1), w && w.V.toFixed(1))], ['Pixhawk shows', Math.round(L.left * 100) + '%'], ['Sticks up, turn', `${t.throttle.toFixed(1)}, ${t.yaw.toFixed(1)}`], ['Sticks move', `${t.pitch.toFixed(1)}, ${t.roll.toFixed(1)}`]], L.motors, 95); chart();
}
function frame(now) {
  requestAnimationFrame(frame); if (now - drawn < 30) return; const dt = Math.min(0.1, (now - last) / 1000 || 0); last = drawn = now;
  let busy = dirty || now < quietAt;
  if (tab === 'fly') { if (sim.fc.armed || !sim.drone.onGround || who.walk !== 'still' || keys.size || jet.drops.length) busy = true; if (busy) { sim.o.over ? 0 : sim.drone.crashed ? settle(dt) : sim.run(dt); view.spin += dt * 9; } }
  else if (playing) { busy = true; T += dt * speed; view.spin += dt * 9; if (T >= flight.end) { T = flight.end; playing = false; $('bPlay').textContent = 'Play again'; } }
  if (!busy) return; dirty = false; (tab === 'fly' ? drawFly : drawReal)();
}
function settle(dt) { const end = sim.n + Math.round(dt * K.HZ); if (!sim.told) { sim.told = true; say('Crashed: ' + sim.drone.crashWhy); } while (sim.n < end) sim.step(); }   // let it fall and come to rest

// ---------- input ----------
function show(t) { tab = t; $('tFly').setAttribute('aria-pressed', t === 'fly'); $('tReal').setAttribute('aria-pressed', t === 'real'); $('flyBox').hidden = $('s1').hidden = $('s2').hidden = t !== 'fly'; $('realBox').hidden = $('play').hidden = t === 'fly'; keys.clear(); if (t === 'real' && !flight) load($('pick').value); view.dist = t === 'fly' ? 4.2 : 2.6; layout(); }
$('tFly').onclick = () => show('fly'); $('tReal').onclick = () => show('real');
$('bView').onclick = () => { onboard = !onboard; $('bView').textContent = onboard ? 'Outside view' : "Drone's camera"; layout(); };
$('bArm').onclick = arm; $('bReset').onclick = start; $('bKill').onclick = () => { sim.drone.powered = false; sim.fc.disarm('Kill: motors off'); wake(); };
document.querySelectorAll('[data-swc]').forEach(b => b.onclick = () => flip(+b.dataset.swc)); document.querySelectorAll('[data-walk]').forEach(b => b.onclick = () => { opt.walk = b.dataset.walk; live(); buttons(); wake(); });
for (const id of ['water', 'charge', 'wind', 'shift', 'weak']) { $(id).value = opt[id]; $(id).oninput = () => { opt[id] = +$(id).value; if (id === 'wind' || id === 'weak') live(); else if (!sim.fc.armed) start(); else if (id === 'water') { sim.drone.water = opt.water / 1000; sim.drone.balance(); } else say('Takes effect when you start over'); buttons(); wake(); }; }
$('setup').onchange = () => { opt.setup = $('setup').value; if (sim.fc.armed) say('Takes effect when you start over'); else start(); }; $('pump').onchange = () => { opt.pump = $('pump').checked; live(); wake(); };
addEventListener('keydown', e => {
  if (/^(INPUT|SELECT)$/.test(e.target.tagName) && e.target.type !== 'checkbox') return; const k = e.key.toLowerCase();
  if (tab === 'real') { if (k === ' ' && e.target.tagName !== 'BUTTON') { e.preventDefault(); $('bPlay').click(); } if (k === 'arrowright' || k === 'arrowleft') { T = clamp(T + (k === 'arrowright' ? 1 : -1), 0, flight ? flight.end : 0); wake(); } return; }
  if (['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright', 'shift'].includes(k)) { keys.add(k); if (k !== 'shift') e.preventDefault(); wake(); } else if (e.repeat) return; else if (k === ' ') { if (e.target.tagName !== 'BUTTON') { e.preventDefault(); arm(); } } else if ('123'.includes(k)) flip(+k - 1); else if (k === 'r') start();
});
addEventListener('keyup', e => keys.delete(e.key.toLowerCase())); addEventListener('blur', () => keys.clear());
for (const [id, x, y] of [['s1', 'x1', 'y1'], ['s2', 'x2', 'y2']]) {
  const s = $(id), dot = s.querySelector('i'), put = (a, b) => { stick[x] = a; stick[y] = b; dot.style.transform = `translate(${a * 38}px,${-b * 38}px)`; wake(); };
  const move = e => { const r = s.getBoundingClientRect(); let a = (e.clientX - r.left - r.width / 2) / (r.width * 0.36), b = -(e.clientY - r.top - r.height / 2) / (r.height * 0.36); const L = Math.hypot(a, b); if (L > 1) { a /= L; b /= L; } put(a, b); };
  s.onpointerdown = e => { s.setPointerCapture(e.pointerId); s.on = true; move(e); }; s.onpointermove = e => { if (s.on) move(e); }; s.onpointerup = s.onpointercancel = () => { s.on = false; put(0, 0); };
}
const touch = new Map(); let pinch = 0; const cv = $('scene');
cv.onpointerdown = e => { cv.setPointerCapture(e.pointerId); touch.set(e.pointerId, [e.clientX, e.clientY]); }; cv.onpointerup = cv.onpointercancel = e => { touch.delete(e.pointerId); pinch = 0; };
cv.onpointermove = e => { const p = touch.get(e.pointerId); if (!p) return; const dx = e.clientX - p[0], dy = e.clientY - p[1]; touch.set(e.pointerId, [e.clientX, e.clientY]); if (touch.size > 1) { const [a, b] = [...touch.values()], d = Math.hypot(a[0] - b[0], a[1] - b[1]); if (pinch) view.dist = clamp(view.dist * pinch / d, 0.7, 40); pinch = d; } else { view.az += dx * 0.007; view.el = clamp(view.el + dy * 0.006, -0.12, 1.5); } wake(); };
cv.addEventListener('wheel', e => { e.preventDefault(); view.dist = clamp(view.dist * Math.exp(e.deltaY * 0.0012), 0.7, 40); wake(); }, { passive: false });
$('bPlay').onclick = () => { if (!flight) return; if (T >= flight.end - 0.05) T = 0; else if (!playing && T === 0) T = Math.max(0, flight.air[0] - 1.5); playing = !playing; $('bPlay').textContent = playing ? 'Pause' : 'Play'; wake(); };
$('bSpeed').onclick = () => { speed = speed === 1 ? 2 : speed === 2 ? 4 : speed === 4 ? 0.25 : 1; $('bSpeed').textContent = speed + 'x'; }; $('ghost').onchange = wake;
const ch = $('chart'), scrub = e => { if (chart.at) { T = chart.at(e.clientX); wake(); } }; ch.onpointerdown = e => { ch.setPointerCapture(e.pointerId); ch.on = true; scrub(e); }; ch.onpointermove = e => { if (ch.on) scrub(e); }; ch.onpointerup = ch.onpointercancel = () => { ch.on = false; };
const pick = $('pick'); for (const n of KestrelFlightList) pick.add(new Option('Log ' + n, n)); pick.value = KestrelFlightList.includes('96') ? '96' : KestrelFlightList[0]; pick.onchange = () => load(pick.value);
// Keep the drone in the middle of the part that no panel covers.
function layout() {
  view.resize(); const box = id => $(id).getBoundingClientRect(), n = box('nums'), phone = view.W <= 760, sticks = box('s1').top;
  const low = tab === 'real' ? box('play').top : onboard ? sticks : phone ? sticks + 45 : view.H;
  if (phone) view.room(0, n.bottom, view.W, low); else view.room(n.right, onboard ? box('top').bottom : 0, box('side').left, low); wake();
}
addEventListener('resize', layout); if (globalThis.ResizeObserver) { const o = new ResizeObserver(layout); for (const id of ['nums', 'side', 'play']) o.observe($(id)); } document.addEventListener('visibilitychange', wake);
globalThis.KestrelApp = { get sim() { return sim; }, get pi() { return pi; }, get T() { return T; }, show, load };
start(); show('fly'); requestAnimationFrame(frame);
})();
