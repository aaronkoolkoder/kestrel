// Draws the 3D scene on a plain 2D canvas (flat-shaded shapes, sorted back to front).
// No graphics card needed, so it stays light on a laptop or phone.
(function () {
const K = globalThis.Kestrel = globalThis.Kestrel || {}, { qrot, clamp } = K;
const SUN = (v => { const n = Math.hypot(...v); return v.map(x => x / n); })([-0.35, -0.55, -0.9]);   // towards the sun (up is negative z)
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

// ---------- building shapes: lists of flat faces { v: corners, n: outward direction, c: colour } ----------
const face = (v, c) => { const n = cross([0, 1, 2].map(i => v[1][i] - v[0][i]), [0, 1, 2].map(i => v[2][i] - v[0][i])), l = Math.hypot(...n) || 1; return { v, n: n.map(x => x / l), c }; };
function outward(faces) {               // make every face point away from the shape's middle
  const m = [0, 0, 0]; let k = 0; for (const f of faces) for (const p of f.v) { m[0] += p[0]; m[1] += p[1]; m[2] += p[2]; k++; } for (let i = 0; i < 3; i++) m[i] /= k;
  for (const f of faces) if (dot(f.n, [0, 1, 2].map(i => f.v[0][i] - m[i])) < 0) f.n = f.n.map(x => -x);
  return faces;
}
function box(x, y, z, sx, sy, sz, c, turn = 0, tilt = 0) {
  const ct = Math.cos(turn), st = Math.sin(turn), ci = Math.cos(tilt), si = Math.sin(tilt), P = [];
  for (const i of [-1, 1]) for (const j of [-1, 1]) for (const k of [-1, 1]) { let a = i * sx / 2, b = j * sy / 2, e = k * sz / 2; [a, e] = [a * ci - e * si, a * si + e * ci]; P.push([x + a * ct - b * st, y + a * st + b * ct, z + e]); }
  return outward([[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]].map(q => face(q.map(i => P[i]), c)));
}
function drum(x, y, z0, z1, r, n, c, r2 = r) {
  const A = [], B = []; for (let i = 0; i < n; i++) { const a = 2 * Math.PI * (i + 0.5) / n; A.push([x + r * Math.cos(a), y + r * Math.sin(a), z0]); B.push([x + r2 * Math.cos(a), y + r2 * Math.sin(a), z1]); }
  const f = [face(A, c), face(B, c)]; for (let i = 0; i < n; i++) { const j = (i + 1) % n; f.push(face([A[i], A[j], B[j], B[i]], c)); } return outward(f);
}
function tube(x0, x1, y, z, r, n, c) { return outward(drum(0, 0, x0, x1, r, n, c).map(f => face(f.v.map(p => [p[2], y + p[0], z + p[1]]), c))); }

// F450 shape from its standard measurements; the add-ons are placed roughly where they sit on the real drone.
const DARK = [52, 58, 66], RED = [204, 62, 48], WHITE = [232, 234, 236], METAL = [150, 156, 164], GUN = [240, 142, 36], TANK = [116, 176, 214];
const MOTORS = [[1, 1], [-1, -1], [1, -1], [-1, 1]].map(([a, b]) => [a * 0.1591, b * 0.1591]);
K.shape = (() => {
  const f = [];
  for (const [x, y] of MOTORS) {
    const t = Math.atan2(y, x), front = x > 0, m = 0.135;
    f.push(...box(m * Math.cos(t), m * Math.sin(t), -0.004, 0.17, 0.026, 0.016, front ? RED : WHITE, t));
    f.push(...box(x * 0.86, y * 0.86, 0.06, 0.02, 0.014, 0.12, front ? RED : WHITE, t));
    f.push(...drum(x, y, -0.036, -0.012, 0.0145, 8, METAL), ...drum(x, y, -0.05, -0.036, 0.004, 5, DARK));
  }
  f.push(...drum(0, 0, -0.022, -0.018, 0.075, 8, DARK), ...drum(0, 0, 0.014, 0.018, 0.075, 8, DARK));
  f.push(...box(0.005, 0, -0.034, 0.082, 0.056, 0.022, [38, 122, 84]));                  // Raspberry Pi
  f.push(...box(-0.052, 0, -0.030, 0.03, 0.04, 0.014, [70, 76, 86]));                    // Pixhawk
  f.push(...box(-0.004, 0, 0.034, 0.105, 0.036, 0.03, [44, 74, 128]));                   // battery
  f.push(...drum(-0.075, 0.06, 0.02, 0.072, 0.026, 8, TANK));                            // water tank
  f.push(...tube(0.05, 0.155, 0, 0.026, 0.009, 6, GUN));                                 // water gun, level
  f.push(...box(0.088, 0, -0.026, 0.012, 0.026, 0.026, [30, 32, 36], 0, 0.19));          // camera, 11 degrees down
  f.push(...drum(-0.075, 0.075, -0.105, -0.093, 0.024, 10, [64, 70, 78]), ...drum(-0.075, 0.075, -0.093, -0.02, 0.003, 4, METAL));   // GPS on the rear right
  return f;
})();

function personShape(c = [74, 108, 160]) {     // standing at the origin, facing +x
  const pants = [58, 62, 74], skin = [214, 168, 136];
  return [...box(0, -0.09, -0.42, 0.13, 0.12, 0.84, pants), ...box(0, 0.09, -0.42, 0.13, 0.12, 0.84, pants), ...box(0, 0, -1.12, 0.2, 0.36, 0.58, c),
    ...box(0, -0.225, -1.1, 0.1, 0.085, 0.58, c), ...box(0, 0.225, -1.1, 0.1, 0.085, 0.58, c), ...drum(0, 0, -1.5, -1.39, 0.055, 8, skin),
    ...drum(0.005, 0, -1.54, -1.48, 0.095, 12, skin, 0.07), ...drum(0.005, 0, -1.68, -1.54, 0.1, 12, skin, 0.1), ...drum(-0.008, 0, -1.75, -1.67, 0.106, 12, [70, 48, 36], 0.075)];
}
K.person = personShape();

// ---------- the view ----------
K.View = class {
  constructor(canvas) { this.cv = canvas; this.g = canvas.getContext('2d', { alpha: false }); this.az = 0.5; this.el = 0.28; this.dist = 3.2; this.look = [0, 0, -0.5]; this.spin = 0; this.resize(); }
  resize() {
    const r = this.cv.getBoundingClientRect(), k = Math.min(globalThis.devicePixelRatio || 1, 1.5);
    this.W = Math.max(50, r.width); this.H = Math.max(50, r.height); this.k = k; this.room(0, 0, this.W, this.H);
    const w = Math.round(this.W * k), h = Math.round(this.H * k); if (this.cv.width !== w || this.cv.height !== h) { this.cv.width = w; this.cv.height = h; }   // setting a size blanks the picture
  }
  room(x0, y0, x1, y1) { this.cx = (x0 + x1) / 2; this.cy = (y0 + y1) / 2; this.fw = x1 - x0; this.fh = y1 - y0; }   // the part no panel covers
  orbit() {                               // camera circling the point it looks at
    const ce = Math.cos(this.el), se = Math.sin(this.el), f = [ce * Math.cos(this.az), ce * Math.sin(this.az), se];
    let c = [0, 1, 2].map(i => this.look[i] - f[i] * this.dist); if (c[2] > -0.08) c[2] = -0.08;
    this.aim(c, f, [-Math.sin(this.az), Math.cos(this.az), 0], 0.95 * Math.min(this.W * 1.15, this.H * 1.5) / 1.5);
  }
  onboard(p, q, tilt) {                   // what the drone's own camera sees
    const f = qrot(q, [Math.cos(tilt), 0, Math.sin(tilt)]); this.aim([0, 1, 2].map(i => p[i] + qrot(q, [0.1, 0, -0.03])[i]), f, qrot(q, [0, 1, 0]), this.frame().w / 2);
  }
  frame() { const w = Math.min(this.fw * 0.96, this.fh * 0.92 * 4 / 3); return { w, h: w * 0.75, x: this.cx - w / 2, y: this.cy - w * 0.375 }; }   // the camera's 4:3 picture
  matte(text) {                          // dim everything outside the camera's picture
    const g = this.g, r = this.frame(); g.fillStyle = 'rgba(20,28,36,.55)'; g.beginPath(); g.rect(0, 0, this.W, this.H); g.rect(r.x, r.y, r.w, r.h); g.fill('evenodd'); g.strokeStyle = '#fff'; g.lineWidth = 1.5; g.strokeRect(r.x, r.y, r.w, r.h);
    g.font = '12px system-ui, sans-serif'; g.textAlign = 'left'; const w = Math.min(r.w - 12, g.measureText(text).width + 14); g.fillStyle = 'rgba(20,28,36,.72)'; g.fillRect(r.x + 6, r.y + r.h - 26, w, 20); g.fillStyle = '#fff'; g.fillText(text, r.x + 13, r.y + r.h - 12, w - 14);
  }
  aim(c, f, r, F) { this.c = c; this.f = f; this.r = r; this.d = cross(f, r); this.F = F; }
  cam(p) { const a = p[0] - this.c[0], b = p[1] - this.c[1], e = p[2] - this.c[2]; return [a * this.r[0] + b * this.r[1] + e * this.r[2], a * this.d[0] + b * this.d[1] + e * this.d[2], a * this.f[0] + b * this.f[1] + e * this.f[2]]; }
  scr(q) { return [this.cx + this.F * q[0] / q[2], this.cy + this.F * q[1] / q[2]]; }
  begin() {
    const g = this.g; g.setTransform(this.k, 0, 0, this.k, 0, 0); this.items = [];
    const hy = Math.abs(this.f[2]) > 0.999 ? -1e4 : this.cy - this.F * Math.tan(Math.asin(clamp(this.f[2], -1, 1)));
    const s = g.createLinearGradient(0, hy - this.H * 0.9, 0, hy); s.addColorStop(0, '#8fbbe0'); s.addColorStop(1, '#e6eff5'); g.fillStyle = s; g.fillRect(0, 0, this.W, this.H);
    const far = 900, x = this.c[0], y = this.c[1];
    this.path([[x - far, y - far, 0], [x + far, y - far, 0], [x + far, y + far, 0], [x - far, y + far, 0]], '#a9bd92');
    const cx = Math.round(this.look[0]), cy = Math.round(this.look[1]);
    for (const [step, reach, col, w] of [[1, 12, 'rgba(70,96,58,.20)', 1], [5, 60, 'rgba(60,86,50,.34)', 1.2]]) {
      const ox = Math.round(cx / step) * step, oy = Math.round(cy / step) * step; g.strokeStyle = col; g.lineWidth = w; g.beginPath();
      for (let i = -reach; i <= reach; i += step) { this.seg([ox + i, oy - reach, 0], [ox + i, oy + reach, 0]); this.seg([ox - reach, oy + i, 0], [ox + reach, oy + i, 0]); }
      g.stroke();
    }
  }
  clip(P) { const N = 0.04, o = []; for (let i = 0; i < P.length; i++) { const a = P[i], b = P[(i + 1) % P.length], ia = a[2] > N, ib = b[2] > N; if (ia) o.push(a); if (ia !== ib) { const t = (N - a[2]) / (b[2] - a[2]); o.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, N]); } } return o; }
  seg(a, b) {
    let p = this.cam(a), q = this.cam(b); const N = 0.05; if (p[2] < N && q[2] < N) return;
    if (p[2] < N || q[2] < N) { const t = (N - p[2]) / (q[2] - p[2]), m = [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t, N]; if (p[2] < N) p = m; else q = m; }
    p = this.scr(p); q = this.scr(q); this.g.moveTo(p[0], p[1]); this.g.lineTo(q[0], q[1]);
  }
  path(P, fill, stroke, w) {
    const C = this.clip(P.map(p => this.cam(p))); if (C.length < 3) return; const g = this.g; g.beginPath(); C.forEach((q, i) => { const s = this.scr(q); if (i) g.lineTo(s[0], s[1]); else g.moveTo(s[0], s[1]); }); g.closePath();
    if (fill) { g.fillStyle = fill; g.fill(); } if (stroke) { g.strokeStyle = stroke; g.lineWidth = w || 1; g.stroke(); }
  }
  line(P, col, w) { const g = this.g; g.strokeStyle = col; g.lineWidth = w; g.lineJoin = 'round'; g.beginPath(); for (let i = 1; i < P.length; i++) this.seg(P[i - 1], P[i]); g.stroke(); }
  shadow(p, r, strength = 0.3) { const h = Math.max(0, -p[2]), a = strength / (1 + h * 0.5), R = r * (1 + h * 0.06), P = []; for (let i = 0; i < 16; i++) { const t = i * Math.PI / 8; P.push([p[0] + R * Math.cos(t), p[1] + R * Math.sin(t), 0]); } this.path(P, `rgba(30,44,26,${a})`); }
  mesh(faces, p, q, o = {}) {             // o.tint: draw in one colour, o.alpha
    for (const f of faces) {
      const n = qrot(q, f.n), v = f.v.map(a => { const r = qrot(q, a); return [r[0] + p[0], r[1] + p[1], r[2] + p[2]]; });
      if (dot(n, [v[0][0] - this.c[0], v[0][1] - this.c[1], v[0][2] - this.c[2]]) > 0) continue;
      const s = 0.62 + 0.42 * Math.max(0, dot(n, SUN)), c = o.tint || f.c; this.add(v, `rgba(${c.map(x => Math.min(255, x * s) | 0)},${o.alpha || 1})`, null, o.bias || 0);
    }
  }
  add(v, fill, stroke, bias = 0) { let z = 0; const C = v.map(p => this.cam(p)); for (const q of C) z += q[2]; z = z / C.length - bias; if (z > 0.02) this.items.push({ z, C, fill, stroke }); }
  drone(p, q, props, o = {}) {
    this.shadow(p, 0.2, o.alpha ? 0.12 : 0.3); this.mesh(K.shape, p, q, o); const col = o.tint ? o.tint : [40, 44, 50];
    MOTORS.forEach((m, i) => {
      const n = props[i], R = 0.127, disc = [], z = -0.045; for (let a = 0; a < 18; a++) disc.push([m[0] + R * Math.cos(a * Math.PI / 9), m[1] + R * Math.sin(a * Math.PI / 9), z]);
      const W = P => P.map(a => { const r = qrot(q, a); return [r[0] + p[0], r[1] + p[1], r[2] + p[2]]; }), t = (this.spin * Math.min(n, 60) + i) * (i < 2 ? -1 : 1), c = Math.cos(t), s = Math.sin(t), b = 0.011;
      if (n > 30) this.add(W(disc), `rgba(${col},.13)`, `rgba(${col},.30)`);
      this.add(W([[m[0] + R * c - b * s, m[1] + R * s + b * c, z], [m[0] + R * c + b * s, m[1] + R * s - b * c, z], [m[0] - R * c + b * s, m[1] - R * s - b * c, z], [m[0] - R * c - b * s, m[1] - R * s + b * c, z]]), `rgba(${col},${n > 30 ? 0.35 : 0.95})`);
    });
  }
  water(drops) {
    const g = this.g; g.strokeStyle = 'rgba(46,132,206,.85)'; g.lineCap = 'round';
    for (const d of drops) { const z = this.cam(d.p)[2]; if (z < 0.1) continue; g.lineWidth = clamp(0.012 * this.F / z, 0.8, 7); g.beginPath(); this.seg(d.p, [0, 1, 2].map(i => d.p[i] - d.v[i] * 0.012)); g.stroke(); }
  }
  flush() {
    const g = this.g; this.items.sort((a, b) => b.z - a.z);
    for (const it of this.items) {
      const C = this.clip(it.C); if (C.length < 3) continue; g.beginPath(); C.forEach((q, i) => { const s = this.scr(q); if (i) g.lineTo(s[0], s[1]); else g.moveTo(s[0], s[1]); }); g.closePath();
      g.fillStyle = it.fill; g.fill(); if (it.stroke) { g.strokeStyle = it.stroke; g.lineWidth = 1; g.stroke(); }
    }
    this.items = [];
  }
  label(p, text, col) { const q = this.cam(p); if (q[2] < 0.1) return; const at = this.scr(q), g = this.g, x = at[0], y = Math.max(at[1], this.cy - this.fh / 2 + 30); g.font = '600 12px system-ui, sans-serif'; g.textAlign = 'center'; const w = g.measureText(text).width + 12; g.fillStyle = 'rgba(255,255,255,.86)'; g.beginPath(); g.roundRect ? g.roundRect(x - w / 2, y - 26, w, 18, 5) : g.rect(x - w / 2, y - 26, w, 18); g.fill(); g.fillStyle = col; g.fillText(text, x, y - 13); }
};
})();
