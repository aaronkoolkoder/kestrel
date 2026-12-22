// The shapes: the drone, the person and the landing mat.
// The drone is built from Ryan's photos (arms, legs, battery, tank holder, Pi tray, gun) and the standard sizes of
// its parts (F450 frame, 2212 motors, 1045 props, Pi 4, Pixhawk 6C Mini, M10 GPS). What sits on top is a best guess.
// Metres, in the simulator's axes: x forward, y right, z DOWN (so "up" is negative z).
(function () {
const K = globalThis.Kestrel = globalThis.Kestrel || {};
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]], sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]], mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2], cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const unit = a => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; }, mix = (a, b, t) => a + (b - a) * t, smooth = (a, b, x) => { const t = Math.max(0, Math.min(1, (x - a) / (b - a))); return t * t * (3 - 2 * t); }, { PI, sin, cos, abs, sign, hypot } = Math;
const turn = (x, y, z) => { const a = cos(x), b = sin(x), c = cos(y), d = sin(y), e = cos(z), f = sin(z); return [e * c, e * d * b - f * a, e * d * a + f * b, f * c, f * d * b + e * a, f * d * a - e * b, -d, c * b, c * a]; };
const apply = (R, v) => [R[0] * v[0] + R[1] * v[1] + R[2] * v[2], R[3] * v[0] + R[4] * v[1] + R[5] * v[2], R[6] * v[0] + R[7] * v[1] + R[8] * v[2]];

// Pictures stuck on the parts, all on one 512 x 512 sheet (drawn by K.sheet below): [left, top, right, bottom].
const PIC = { battery: [8, 8, 432, 138], pixhawk: [8, 150, 220, 306], gps: [232, 150, 360, 278], face: [8, 320, 168, 504], blank: [500, 500, 504, 504] };

// Light copies, for shadows and for things that are small on the screen: fewer corners around every tube, plain boxes.
let light = false; const few = (n, least = 5) => light ? Math.max(least, Math.round(n * 0.36)) : n, lightly = (on, fn) => { light = on; try { return fn(); } finally { light = false; } };

// ---------- a bag of triangles ----------
class Mesh {
  constructor() { this.P = []; this.N = []; this.C = []; this.M = []; this.U = []; this.I = []; this.F = []; this.bone = 0; this.paint([200, 200, 200]); }
  paint(c, rough = 0.5, metal = 0, glow = 0) { this.c = c; this.r = [rough, metal, glow]; return this; }
  within(t, R, fn) { this.F.push({ t, R: R || [1, 0, 0, 0, 1, 0, 0, 0, 1] }); fn(); this.F.pop(); return this; }     // build in a moved and turned frame
  put(p, n, uv) {
    for (let i = this.F.length; i--;) { const f = this.F[i]; p = add(apply(f.R, p), f.t); n = apply(f.R, n); }
    this.P.push(p[0], p[1], p[2]); this.N.push(n[0], n[1], n[2]); this.C.push(this.c[0], this.c[1], this.c[2], 255); this.M.push(this.r[0], this.r[1], this.r[2], this.bone);
    if (uv) this.U.push(uv[0] / 512, uv[1] / 512); else this.U.push(502 / 512, 502 / 512); return this.P.length / 3 - 1;
  }
  tri(a, b, c) {                          // turned so that it faces the way its corners' normals point
    if (a === b || b === c || a === c) return; const P = this.P, N = this.N, at = i => [P[3 * i], P[3 * i + 1], P[3 * i + 2]], A = at(a), g = cross(sub(at(b), A), sub(at(c), A));
    if (g[0] * (N[3 * a] + N[3 * b] + N[3 * c]) + g[1] * (N[3 * a + 1] + N[3 * b + 1] + N[3 * c + 1]) + g[2] * (N[3 * a + 2] + N[3 * b + 2] + N[3 * c + 2]) < 0) this.I.push(a, c, b); else this.I.push(a, b, c);
  }
  quad(a, b, c, d) { this.tri(a, b, c); this.tri(a, c, d); }
  flat(ps, n, uvs) { const k = ps.map((p, i) => this.put(p, n, uvs && uvs[i])); for (let i = 2; i < k.length; i++) this.tri(k[0], k[i - 1], k[i]); }

  // Box with softened edges.
  box(c, s, b = 0.0008) {
    const h = [s[0] / 2, s[1] / 2, s[2] / 2], id = [[], [], []]; b = light ? 0 : Math.min(b, h[0], h[1], h[2]);
    for (let a = 0; a < 3; a++) for (let k = 0; k < 8; k++) { const g = [k & 1 ? 1 : -1, k & 2 ? 1 : -1, k & 4 ? 1 : -1], n = [0, 0, 0]; n[a] = g[a]; id[a][k] = this.put(add(c, [0, 1, 2].map(i => g[i] * (i === a ? h[i] : h[i] - b))), n); }
    for (let o = 0; o < 3; o++) {
      const p = (o + 1) % 3, q = (o + 2) % 3, O = 1 << o, A = 1 << p, B = 1 << q;
      for (const s of [0, O]) this.quad(id[o][s], id[o][s | A], id[o][s | A | B], id[o][s | B]); if (light) continue;
      for (const s of [0, A]) for (const t of [0, B]) this.quad(id[p][s | t], id[p][s | t | O], id[q][s | t | O], id[q][s | t]);
    }
    if (!light) for (let k = 0; k < 8; k++) this.tri(id[0][k], id[1][k], id[2][k]); return this;
  }

  // Pulls an outline along points { p, w, h } (half width, half height). e: 2 is round, 6 nearly square.
  // side + up: the outline never turns. across: its width keeps that direction, its height follows the path.
  sweep(at, o = {}) {
    const n = few(o.n || 10, 4), pow = 2 / (o.e || 2), rings = [], up = o.up || [0, 0, -1], S = at.slice();
    if (o.round) for (const end of [0, 1]) {          // rounded ends
      const a = end ? S[S.length - 1] : S[0], b = end ? S[S.length - 2] : S[1], t = unit(sub(a.p, b.p)), r = Math.min(a.w, a.h), more = [0.5, 0.86, 0.995].map((s, i) => ({ p: add(a.p, mul(t, r * s)), w: a.w * [0.87, 0.5, 0.06][i], h: a.h * [0.87, 0.5, 0.06][i] }));
      if (end) S.push(...more); else S.unshift(...more.reverse());
    }
    S.forEach((s, i) => {
      const t = unit(sub(S[Math.min(S.length - 1, i + 1)].p, S[Math.max(0, i - 1)].p)), x = o.side || o.across || unit(cross(t, up)), y = o.side ? up : unit(cross(x, t)), ring = [];
      const lean = i && i < S.length - 1 ? (S[i - 1].w - S[i + 1].w) / (hypot(...sub(S[i + 1].p, S[i - 1].p)) || 1) : 0;
      for (let k = 0; k < n; k++) { const a = 2 * PI * (k + 0.5) / n, c = cos(a), d = sin(a), cx = sign(c) * abs(c) ** pow, cy = sign(d) * abs(d) ** pow; ring.push([add(s.p, add(mul(x, cx * s.w), mul(y, cy * s.h))), unit(add(unit(add(mul(x, sign(c) * abs(c) ** (2 - pow) / s.w), mul(y, sign(d) * abs(d) ** (2 - pow) / s.h))), mul(t, Math.max(-1, Math.min(2, lean)))))]); }
      rings.push({ ring, t, at: s.p });
    });
    const ids = rings.map(r => r.ring.map(([p, m]) => this.put(p, m)));
    for (let i = 1; i < ids.length; i++) for (let k = 0; k < n; k++) { const j = (k + 1) % n; this.quad(ids[i - 1][k], ids[i - 1][j], ids[i][j], ids[i][k]); }
    if (!o.open) for (const end of [0, rings.length - 1]) { const r = rings[end], m = end ? r.t : mul(r.t, -1), c = this.put(r.at, m), e = r.ring.map(([p]) => this.put(p, m)); for (let k = 0; k < n; k++) this.tri(c, e[k], e[(k + 1) % n]); }
    return this;
  }

  // Spins an outline of [radius, along] around an axis. Corners sharper than about 35 degrees stay crisp.
  lathe(c, prof, o = {}) {
    const n = few(o.n || 20, 6), A = o.axis || [0, 0, 1], B = unit(cross(A, abs(A[0]) > 0.7 ? [0, 1, 0] : [1, 0, 0])), D = cross(A, B), seg = []; let big = 0, out = 1;
    for (let i = 1; i < prof.length; i++) { const dr = prof[i][0] - prof[i - 1][0], dz = prof[i][1] - prof[i - 1][1], l = hypot(dr, dz) || 1; seg.push([dz / l, -dr / l]); if (abs(dz) > big) { big = abs(dz); out = sign(dz); } }
    const row = (p, m) => { const r = []; for (let k = 0; k <= n; k++) { const a = 2 * PI * k / n, x = add(mul(B, cos(a)), mul(D, sin(a))); r.push(this.put(add(c, add(mul(x, p[0]), mul(A, p[1]))), add(mul(x, m[0] * (o.s || out)), mul(A, m[1] * (o.s || out))))); } return r; };
    const avg = (a, b) => { const v = [a[0] + b[0], a[1] + b[1]], l = hypot(...v) || 1; return [v[0] / l, v[1] / l]; }, soft = (a, b) => a && b && a[0] * b[0] + a[1] * b[1] > 0.8;
    let prev = null;
    for (let i = 0; i < seg.length; i++) { const a = prev && soft(seg[i - 1], seg[i]) ? prev : row(prof[i], seg[i]), b = row(prof[i + 1], soft(seg[i], seg[i + 1]) ? avg(seg[i], seg[i + 1]) : seg[i]); for (let k = 0; k < n; k++) this.quad(a[k], a[k + 1], b[k + 1], b[k]); prev = b; }
    return this;
  }
  ball(c, r, n = 14) {                    // r: one radius, or three
    n = few(n, 6); const R = r.length ? r : [r, r, r], m = Math.max(4, n >> 1), id = [];
    for (let i = 0; i <= m; i++) { const f = PI * i / m, w = []; for (let k = 0; k <= n; k++) { const a = 2 * PI * k / n, d = [sin(f) * cos(a), sin(f) * sin(a), -cos(f)]; w.push(this.put(add(c, [d[0] * R[0], d[1] * R[1], d[2] * R[2]]), unit([d[0] / R[0], d[1] / R[1], d[2] / R[2]]))); } id.push(w); }
    for (let i = 0; i < m; i++) for (let k = 0; k < n; k++) this.quad(id[i][k], id[i][k + 1], id[i + 1][k + 1], id[i + 1][k]); return this;
  }
  // Flat plate from an outline that can be seen whole from its middle.
  plate(out, z0, z1) {
    const n = out.length, rim = (z, s) => { const c = this.put([0, 0, z], [0, 0, s]), e = out.map(p => this.put([p[0], p[1], z], [0, 0, s])); e.forEach((a, i) => this.tri(c, a, e[(i + 1) % n])); }; rim(Math.min(z0, z1), -1); rim(Math.max(z0, z1), 1);
    const nor = out.map((p, i) => { const a = out[(i + n - 1) % n], b = out[(i + 1) % n]; return unit([b[1] - a[1], a[0] - b[0], 0]); }), s = nor[0][0] * out[0][0] + nor[0][1] * out[0][1] < 0 ? -1 : 1, A = out.map((p, i) => this.put([p[0], p[1], z0], mul(nor[i], s))), B = out.map((p, i) => this.put([p[0], p[1], z1], mul(nor[i], s)));
    out.forEach((_, i) => this.quad(A[i], A[(i + 1) % n], B[(i + 1) % n], B[i])); return this;
  }
  // Flat panel with a hole: two outlines with the same number of corners, t thick.
  panel(out, hole, z, t) {
    const n = out.length, at = (p, h) => [p[0], p[1], h];
    for (const [h, s] of [[z - t / 2, -1], [z + t / 2, 1]]) { const O = out.map(p => this.put(at(p, h), [0, 0, s])), H = hole.map(p => this.put(at(p, h), [0, 0, s])); for (let i = 0; i < n; i++) this.quad(O[i], O[(i + 1) % n], H[(i + 1) % n], H[i]); }
    for (let i = 0; i < n; i++) { const a = hole[i], b = hole[(i + 1) % n]; if (a[0] === b[0] && a[1] === b[1]) continue; const m = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2], c = hole.reduce((s, p) => [s[0] + p[0] / n, s[1] + p[1] / n], [0, 0]); let k = unit([b[1] - a[1], a[0] - b[0], 0]); if (k[0] * (c[0] - m[0]) + k[1] * (c[1] - m[1]) < 0) k = mul(k, -1); this.flat([at(a, z - t / 2), at(b, z - t / 2), at(b, z + t / 2), at(a, z + t / 2)], k); }
    return this;
  }
  card(a, b, c, d, n, pic) { const [l, t, r, u] = PIC[pic]; this.flat([a, b, c, d], n, [[l, t], [r, t], [r, u], [l, u]]); return this; }

  // How much open sky each corner sees: rough shading for nooks, worked out once on a grid of small cells.
  nooks(cell, reach, strength = 1) {
    const P = this.P, N = this.N, I = this.I, lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9]; for (let i = 0; i < P.length; i++) { lo[i % 3] = Math.min(lo[i % 3], P[i]); hi[i % 3] = Math.max(hi[i % 3], P[i]); }
    const d = [0, 1, 2].map(i => Math.ceil((hi[i] - lo[i]) / cell) + 3), g = new Uint8Array(d[0] * d[1] * d[2]), cellOf = (x, y, z) => { const a = ((x - lo[0]) / cell + 1) | 0, b = ((y - lo[1]) / cell + 1) | 0, c = ((z - lo[2]) / cell + 1) | 0; return a < 0 || b < 0 || c < 0 || a >= d[0] || b >= d[1] || c >= d[2] ? -1 : a + d[0] * (b + d[1] * c); };
    for (let i = 0; i < I.length; i += 3) { const a = I[i] * 3, b = I[i + 1] * 3, c = I[i + 2] * 3, u = [P[b] - P[a], P[b + 1] - P[a + 1], P[b + 2] - P[a + 2]], v = [P[c] - P[a], P[c + 1] - P[a + 1], P[c + 2] - P[a + 2]], k = Math.max(1, Math.ceil(Math.max(hypot(...u), hypot(...v)) / cell * 1.3)); for (let s = 0; s <= k; s++) for (let t = 0; t <= k - s; t++) { const q = cellOf(P[a] + (u[0] * s + v[0] * t) / k, P[a + 1] + (u[1] * s + v[1] * t) / k, P[a + 2] + (u[2] * s + v[2] * t) / k); if (q >= 0) g[q] = 1; } }
    const rays = []; for (let i = 0; i < 40; i++) { const z = 1 - (i + 0.5) / 20, r = Math.sqrt(1 - z * z), a = i * 2.39996; rays.push([r * cos(a), r * sin(a), z]); } const steps = Math.round(reach / cell);
    for (let i = 0; i < P.length; i += 3) {
      const n = [N[i], N[i + 1], N[i + 2]]; let open = 0, all = 0;
      for (const r of rays) { const w = dot(n, r); if (w < 0.18) continue; all += w; let see = 1; for (let s = 1; s <= steps; s++) { const l = cell * (s + 0.6), q = cellOf(P[i] + n[0] * cell * 1.3 + r[0] * l, P[i + 1] + n[1] * cell * 1.3 + r[1] * l, P[i + 2] + n[2] * cell * 1.3 + r[2] * l); if (q < 0) break; if (g[q]) { see = s / steps * 0.8; break; } } open += w * see; }
      this.C[i / 3 * 4 + 3] = Math.round(255 * (1 - strength * (1 - open / (all || 1))));
    }
    return this;
  }
}
K.Mesh = Mesh;

// Smooth curve through points { p, w, h }.
function curve(S, k = 4) {
  k = few(k, 1); const out = [], f = (a, b, c, d, t) => 0.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (3 * b - a - 3 * c + d) * t * t * t);
  for (let i = 0; i < S.length - 1; i++) { const q = [S[Math.max(0, i - 1)], S[i], S[i + 1], S[Math.min(S.length - 1, i + 2)]]; for (let j = 0; j < k; j++) { const t = j / k, g = h => f(h(q[0]), h(q[1]), h(q[2]), h(q[3]), t); out.push({ p: [0, 1, 2].map(a => g(s => s.p[a])), w: g(s => s.w), h: g(s => s.h) }); } }
  out.push(S[S.length - 1]); return out;
}
const wire = (m, pts, r, k = 4, n = 7) => m.sweep(curve(pts.map(p => ({ p, w: r, h: r })), k), { n });

// ---------- the drone ----------
const MOTORS = K.MOTORS = [[1, 1], [-1, -1], [1, -1], [-1, 1]].map(([a, b]) => [a * 0.1591, b * 0.1591]);
const RED = [186, 34, 27], WHITE = [226, 227, 224], PRINT = [236, 235, 230], BLACK = [19, 20, 22], CARBON = [27, 29, 32], STEEL = [180, 184, 190], COPPER = [190, 104, 56], RUBBER = [26, 26, 28];

function arm(m, front, cw) {              // built along x from the middle of the drone out to the motor
  const col = front ? RED : WHITE, rail = [[.040, .0170, -.018, .018], [.0555, .0168, -.018, .018], [.0580, .0166, -.018, .0115], [.0625, .0162, -.018, .0045], [.0700, .0154, -.018, -.0005], [.084, .0140, -.018, -.0042], [.110, .0123, -.0178, -.0062], [.150, .0109, -.0170, -.0066], [.185, .0109, -.0155, -.0058], [.208, .0128, -.0138, -.0040], [.216, .0142, -.0130, -.0030]];
  m.paint(col, 0.42);
  for (const s of [-1, 1]) m.sweep(rail.map(([r, y, a, b]) => ({ p: [r, s * y, (a + b) / 2], w: .0021, h: (b - a) / 2 })), { side: [0, 1, 0], n: 12, e: 6 });
  m.box([.050, 0, -.0158], [.022, .034, .0044], .0008).box([.050, 0, .0158], [.022, .034, .0044], .0008).box([.0415, 0, 0], [.003, .030, .030], .0006);
  const side = r => { for (let i = 1; i < rail.length; i++) if (r <= rail[i][0]) { const a = rail[i - 1], b = rail[i], t = (r - a[0]) / (b[0] - a[0]); return a.map((x, j) => mix(x, b[j], t)); } return rail[rail.length - 1]; };
  for (let i = 0, r = .064; r < .20; i++, r += .0195) { const a = side(r), b = side(Math.min(.206, r + .0195)), s = i % 2 ? 1 : -1; m.sweep([{ p: [a[0], s * a[1], a[2] + .0042], w: .0015, h: .0036 }, { p: [b[0], -s * b[1], b[2] + .0042], w: .0015, h: .0036 }], { n: 8, e: 5 }); }
  m.lathe([.225, 0, 0], [[0, -.0132], [.0172, -.0132], [.0180, -.0126], [.0180, -.0052], [.0170, -.0044], [0, -.0044]], { n: 28 });
  m.sweep(curve([{ p: [.234, 0, -.007], w: .0098, h: .0042 }, { p: [.2425, 0, .007], w: .0082, h: .0034 }, { p: [.2462, 0, .027], w: .0066, h: .0030 }, { p: [.248, 0, .046], w: .0062, h: .0034 }]), { up: [1, 0, 0], n: 12, e: 5 });
  m.paint(STEEL, 0.3, 1); for (const y of [-.0115, .0115]) m.lathe([.052, y, -.0202], [[0, -.0030], [.0019, -.0030], [.0030, -.0022], [.0032, 0]], { n: 10 });

  m.paint([16, 17, 19], 0.28).box([.124, 0, .0004], [.050, .0240, .0108], .0026);                      // speed controller, zip-tied under the arm
  m.paint([10, 10, 11], 0.5).box([.112, 0, -.0060], [.0032, .0272, .0258], .0006).box([.138, 0, -.0060], [.0032, .0262, .0252], .0006);
  m.paint([176, 22, 18], 0.35); wire(m, [[.101, .0045, .001], [.088, .0058, -.0005], [.074, .0064, .0035], [.063, .0064, .011], [.052, .0060, .0165]], .0017);
  m.paint([14, 14, 15], 0.35); wire(m, [[.101, -.0045, .001], [.088, -.0058, -.0005], [.074, -.0064, .0035], [.063, -.0064, .011], [.052, -.0060, .0165]], .0017);
  for (const y of [-1, 0, 1]) wire(m, [[.147, y * .0055, .000], [.165, y * .0050, -.0045], [.190, y * .0048, -.0085], [.212, y * .0055, -.0098]], .0012, 3, 6);

  // 2212 motor: mount, copper windings, bell, shaft and the self-tightening nut.
  m.paint([52, 54, 58], 0.4, 0.8).lathe([.225, 0, 0], [[.0125, -.0128], [.0125, -.0146], [.0100, -.0152], [.0060, -.0152]], { n: 24 });
  m.paint(COPPER, 0.42, 0.9).lathe([.225, 0, 0], [[.0104, -.0146], [.0112, -.0154], [.0112, -.0178], [.0104, -.0186]], { n: 24 });
  m.paint([44, 46, 50], 0.32, 0.85).lathe([.225, 0, 0], [[.0118, -.0176], [.0139, -.0176], [.0139, -.0300], [.0132, -.0326], [.0118, -.0344], [.0095, -.0350], [.0040, -.0352]], { n: 32 });
  m.paint([200, 203, 208], 0.22, 1).lathe([.225, 0, 0], [[.0140, -.0194], [.01415, -.0196], [.01415, -.0212], [.0140, -.0214]], { n: 32 }).lathe([.225, 0, 0], [[.0042, -.0350], [.0042, -.0412]], { n: 14 });
  m.paint(cw ? [196, 199, 204] : [30, 31, 34], 0.28, cw ? 1 : 0.7).lathe([.225, 0, 0], [[0, -.0592], [.0026, -.0588], [.0046, -.0572], [.0056, -.0546], [.0060, -.0498], [.0060, -.0488]], { n: 18 });
}

function leg(m) {                         // tall black landing leg: two rails with long slots, as in the photo
  const S0 = light; light = false; const S = curve([[.044, .0250], [.064, .0262], [.086, .0335], [.106, .0515], [.121, .0795], [.133, .1130], [.143, .1500], [.150, .1850]].map(p => ({ p: [p[0], 0, p[1]], w: 0, h: 0 })), 5), n = S.length - 1; light = S0;
  const at = (i, d) => { const a = S[Math.max(0, i - 1)].p, b = S[Math.min(n, i + 1)].p, t = unit(sub(b, a)); return add(S[i].p, [t[2] * d, 0, -t[0] * d]); }, gap = i => mix(.0068, .0036, i / n) * (i < 3 ? 0.75 + i * 0.08 : 1), wide = i => mix(.0062, .0044, i / n);
  m.paint(BLACK, 0.3); for (const s of [-1, 1]) m.sweep(S.map((_, i) => ({ p: at(i, s * gap(i)), w: wide(i), h: .0016 })).filter((_, i) => !light || i % 4 === 0 || i === n), { across: [0, 1, 0], n: 10, e: 4 });
  for (const [a, b] of [[0, 3], [11, 12], [14, 15], [22, 23], [31, 35]]) { const mid = []; for (let i = a; i <= Math.min(n, b); i += light ? Math.max(1, Math.min(n, b) - a) : 1) mid.push({ p: S[i].p, w: wide(i) * 0.96, h: gap(i) }); m.sweep(mid, { across: [0, 1, 0], n: 8, e: 5 }); }
  m.paint(RUBBER, 0.85).ball([.1505, 0, .1858], [.0088, .0074, .0042], 12);
}

K.droneShape = small => lightly(small, () => {
  const m = new Mesh(), lobes = k => { const o = []; for (let i = 0; i < 64; i++) { const a = 2 * PI * i / 64, r = k - 0.0105 * cos(4 * a); o.push([r * cos(a), r * sin(a)]); } return o; };
  MOTORS.forEach(([x, y], i) => m.within([0, 0, 0], turn(0, 0, Math.atan2(y, x)), () => { arm(m, x > 0, i > 1); leg(m); }));
  m.paint(CARBON, 0.38).plate(lobes(.0645), .0182, .0202).plate(lobes(.0635), -.0202, -.0182);
  m.paint(STEEL, 0.3, 1); for (const [x, y] of [[.018, .050], [-.018, .050], [.018, -.050], [-.018, -.050]]) m.lathe([x, y, .0182], [[0, -.0024], [.0022, -.0024], [.0026, -.0018], [.0026, 0]], { n: 10 });

  // Between the plates: the battery (it can slide back) and its leads.
  m.bone = 1; m.paint([17, 17, 20], 0.32).box([0, 0, .0004], [.106, .0320, .0326], .0040);
  m.paint([255, 255, 255], 0.3); for (const s of [-1, 1]) m.card([s * .0492, s * .01612, .0142], [-s * .0492, s * .01612, .0142], [-s * .0492, s * .01612, -.0134], [s * .0492, s * .01612, -.0134], [0, s, 0], 'battery');
  m.paint([176, 22, 18], 0.35); wire(m, [[.052, .005, -.003], [.064, .007, -.004], [.074, .009, -.001], [.083, .008, .001]], .0019); m.paint([14, 14, 15], 0.35); wire(m, [[.052, -.001, -.003], [.064, .000, -.004], [.074, .002, -.001], [.083, .002, .001]], .0019);
  m.paint([226, 178, 32], 0.45).box([.089, .005, .001], [.014, .0165, .0080], .0010);                    // XT60 plug
  m.paint([222, 222, 218], 0.45); wire(m, [[.052, -.008, .006], [.064, -.015, .008], [.074, -.024, .006]], .0010); m.box([.0765, -.0262, .0055], [.0050, .0112, .0078], .0006); m.bone = 0;

  // On top: Pixhawk, radio receiver, GPS on its mast at the rear-right arm screws.
  m.paint([24, 25, 28], 0.4).box([.004, 0, -.0246], [.0540, .0396, .0088], .0012); m.paint([206, 209, 212], 0.42).box([.004, 0, -.0322], [.0440, .0384, .0072], .0018); m.card([.0250, -.0184, -.03592], [.0250, .0184, -.03592], [-.0170, .0184, -.03592], [-.0170, -.0184, -.03592], [0, 0, -1], 'pixhawk');
  m.paint([12, 12, 13], 0.5); for (const x of [.0285, -.0205]) for (const y of [-.0135, -.0045, .0045, .0135]) m.box([x, y, -.0296], [.0044, .0076, .0030], .0004);
  m.paint([20, 235, 110], 0.4, 0, 1).box([.0215, .0140, -.0360], [.0022, .0022, .0006], .0002);
  m.paint([22, 23, 25], 0.42).box([-.0450, -.0085, -.0275], [.0250, .0440, .0140], .0014); m.paint([12, 12, 13], 0.5); wire(m, [[-.050, -.030, -.030], [-.062, -.044, -.031], [-.082, -.062, -.030], [-.104, -.080, -.028]], .0009); wire(m, [[-.050, .010, -.031], [-.066, .012, -.036], [-.088, .010, -.042], [-.112, .006, -.045]], .0009);
  m.paint([18, 19, 21], 0.45).lathe([-.0435, .0435, 0], [[.0095, -.0202], [.0095, -.0225], [.0050, -.0250], [.0048, -.0300], [.0028, -.0305]], { n: 18 }); m.paint([58, 61, 66], 0.35, 0.6).lathe([-.0435, .0435, 0], [[.0028, -.0300], [.0028, -.1130]], { n: 12 });
  m.paint([18, 19, 21], 0.45).lathe([-.0435, .0435, 0], [[.0030, -.1060], [.0190, -.1110], [.0200, -.1118], [.0200, -.1130]], { n: 24 }); m.paint([15, 16, 18], 0.3).lathe([-.0435, .0435, 0], [[.0222, -.1130], [.0246, -.1140], [.0250, -.1160], [.0250, -.1240], [.0240, -.1262], [.0215, -.1272], [0, -.1272]], { n: 32 });
  m.paint([255, 255, 255], 0.3); { const g = .0150, z = -.12735; m.card([-.0435 + g, .0435 - g, z], [-.0435 + g, .0435 + g, z], [-.0435 - g, .0435 + g, z], [-.0435 - g, .0435 - g, z], [0, 0, -1], 'gps'); }
  m.paint([13, 13, 14], 0.5); wire(m, [[-.0410, .0405, -.108], [-.0385, .0385, -.085], [-.0350, .0340, -.050], [-.0270, .0230, -.034], [-.0220, .0140, -.030]], .0011);

  // Under the plate: printed mount, tank holder with its hexagon windows, Pi tray, gun holder.
  m.paint(PRINT, 0.58); for (const [x, y] of [[.03, .026], [.03, -.026], [-.03, .026], [-.03, -.026]]) m.lathe([x, y, 0], [[.0042, .0200], [.0042, .0312]], { n: 12 });
  m.box([.004, 0, .0330], [.188, .0640, .0040], .0008); for (const s of [-1, 1]) {
    m.box([-.0430, s * .0400, .0400], [.0860, .0050, .0100], .0008); m.box([-.0060, s * .0410, .0470], [.0340, .0060, .0120], .0010); m.box([-.0100, s * .0400, .1080], [.0300, .0080, .0110], .0010);
    m.within([0, s * .0360, 0], turn(PI / 2, 0, 0), () => {      // the wall, drawn flat: x along the drone, y down
      const T = .0350, B = .1160; for (const x of [-.0580, -.0350, -.0120]) { const l = x - .0115, r = x + .0115, a = x - .0090, b = x + .0090; m.panel([[x, T], [r, T], [r, .0600], [r, .0860], [r, B], [x, B], [l, B], [l, .0860], [l, .0600], [l, T]], [[x, .0480], [b, .0600], [b, .0600], [b, .0860], [b, .0860], [x, .0980], [a, .0860], [a, .0860], [a, .0600], [a, .0600]], 0, .0030); }
      m.box([-.0797, (T + B) / 2, 0], [.0205, B - T, .0030], .0004).box([.0018, (T + B) / 2, 0], [.0046, B - T, .0030], .0004);
    });
    m.box([-.0430, s * .0300, .1152], [.0940, .0120, .0024], .0006);
  }
  m.box([.0510, 0, .0372], [.0980, .0660, .0030], .0010); m.box([.0510, 0, .0690], [.0920, .0640, .0024], .0008).box([.0958, 0, .0560], [.0024, .0640, .0270], .0008);
  for (const s of [-1, 1]) { m.paint(PRINT, 0.58).box([.0560, s * .0314, .0580], [.0820, .0022, .0230], .0006); m.paint([46, 47, 50], 0.8); for (let i = 0; i < 9; i++) m.box([.0230 + i * .0086, s * .0325, .0610], [.0042, .0006, .0068], .0001); }
  m.paint([26, 104, 58], 0.45).box([.0520, 0, .0420], [.0850, .0560, .0014], .0003);
  for (const y of [-.0190, 0, .0190]) { m.paint([190, 193, 198], 0.28, 1).box([.0150, y, .0510], [.0190, .0146, .0160], .0005); m.paint(y > .01 ? [24, 24, 26] : [22, 70, 168], 0.5); for (const z of y > .01 ? [.0510] : [.0472, .0548]) m.box([.0054, y, z], [.0008, .0112, y > .01 ? .0110 : .0046], .0002); }
  m.paint([24, 24, 26], 0.5).box([.0500, 0, .0452], [.0150, .0150, .0050], .0006);

  m.paint(PRINT, 0.58).box([.0120, 0, .1240], [.0700, .0440, .0026], .0008); for (const s of [-1, 1]) m.box([.0060, s * .0208, .1150], [.0560, .0026, .0170], .0008); m.box([.0560, 0, .1160], [.0300, .0220, .0026], .0008).box([.0560, 0, .1010], [.0026, .0300, .0320], .0008);
  m.paint([18, 18, 20], 0.36).box([-.0130, 0, .1080], [.0640, .0310, .0200], .0024).sweep(curve([{ p: [.018, 0, .1070], w: .0088, h: .0088 }, { p: [.036, 0, .1070], w: .0086, h: .0086 }, { p: [.054, 0, .1070], w: .0074, h: .0074 }], 2), { n: 16 }).lathe([.0600, 0, .1070], [[.0074, -.0060], [.0074, .0010], [.0052, .0030], [.0040, .0036], [.0040, .0068], [.0022, .0070], [.0020, .0050]], { n: 18, axis: [1, 0, 0] });      // gun, level, nozzle at the front
  m.paint([24, 24, 26], 0.4).lathe([.0440, .0100, .1070], [[.0034, 0], [.0034, .0085], [.0042, .0090], [.0042, .0120], [.0030, .0124]], { n: 12, axis: [0, 1, 0] });
  m.paint([198, 206, 210], 0.12); wire(m, [[-.0340, .0140, .1150], [-.0280, .0240, .1290], [-.0100, .0300, .1370], [.0160, .0320, .1350], [.0360, .0290, .1200], [.0440, .0220, .1075]], .0032, 6, 10);                // hose
  m.paint([24, 92, 54], 0.45).box([.0582, 0, .0935], [.0012, .0250, .0240], .0002); m.within([.0588, 0, .0925], turn(0, -11 * PI / 180, 0), () => { m.paint([14, 14, 16], 0.32).lathe([0, 0, 0], [[.0082, 0], [.0082, .0050], [.0070, .0062], [.0070, .0128], [.0076, .0134], [.0076, .0156], [.0062, .0160], [.0056, .0140]], { n: 24, axis: [1, 0, 0] }); m.paint([18, 26, 48], 0.05).lathe([0, 0, 0], [[.0057, .0138], [.0040, .0152], [.0020, .0159], [0, .0161]], { n: 20, axis: [1, 0, 0] }); });
  m.paint([214, 215, 212], 0.5); m.sweep(curve([[.0400, 0, .0700], [.0330, 0, .0760], [.0300, 0, .0850], [.0360, 0, .0930], [.0480, 0, .0965], [.0570, 0, .0985]].map(p => ({ p, w: .0080, h: .0004 }))), { across: [0, 1, 0], n: 8, e: 6 });
  return m.nooks(.0042, .060, 0.92);
});

K.tank = { at: [-.0420, 0, .0805], r: .0335, half: .0270 };
K.tankShape = () => {                     // clear plastic
  const m = new Mesh(), { at: c, r, half: h } = K.tank; m.paint([176, 184, 190], 0.08);
  m.lathe(c, [[0, -h], [r * .70, -h], [r * .88, -h * .91], [r * .97, -h * .72], [r, -h * .1], [r, h * .1], [r * .97, h * .72], [r * .88, h * .91], [r * .70, h], [0, h]], { n: 36, axis: [0, 1, 0] });
  for (const s of [-1, 1]) { m.lathe(add(c, [0, s * h, 0]), [[r * .26, 0], [r * .26, s * .0014], [r * .33, s * .0014], [r * .33, 0]], { n: 24, axis: [0, 1, 0] }); for (const [x, z] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) m.box(add(c, [x * r * .52, s * (h + .0004), z * r * .52]), [x ? r * .36 : .0022, .0014, z ? r * .36 : .0022], .0004); }
  return m;
};
K.waterShape = full => {                  // what is left in the tank, flat on top
  const m = new Mesh(), { at: c, r: R, half } = K.tank, r = R * .95, h = half * .90; m.paint([70, 148, 206], 0.05); full = Math.max(0, Math.min(1, full)); if (full < 0.01) return m;
  let a = 0, b = PI; for (let i = 0; i < 30; i++) { const t = (a + b) / 2; if ((t - sin(t) * cos(t)) / PI < full) a = t; else b = t; } const n = 28, E = []; for (let i = 0; i <= n; i++) { const t = -a + 2 * a * i / n; E.push([r * sin(t), r * cos(t)]); }   // a: half the angle under water
  const at = (e, y) => [c[0] + e[0], c[1] + y, c[2] + e[1]]; for (const s of [-1, 1]) m.flat(E.map(e => at(e, s * h)), [0, s, 0]);
  for (let i = 0; i < n; i++) { const u = E[i], v = E[i + 1], k = [m.put(at(u, -h), [u[0] / r, 0, u[1] / r]), m.put(at(v, -h), [v[0] / r, 0, v[1] / r]), m.put(at(v, h), [v[0] / r, 0, v[1] / r]), m.put(at(u, h), [u[0] / r, 0, u[1] / r])]; m.quad(...k); }
  if (a < PI - 0.02) m.flat([at(E[0], -h), at(E[n], -h), at(E[n], h), at(E[0], h)], [0, 0, -1]); return m;
};

// A 1045 prop. s = 1 turns clockwise seen from above, -1 the other way.
K.propShape = s => {
  const m = new Mesh(), R = .127, P = .1143; m.paint([15, 16, 18], 0.3);
  const chord = [[.05, .0105], [.12, .0150], [.2, .0210], [.3, .0258], [.4, .0270], [.5, .0262], [.6, .0242], [.7, .0214], [.8, .0184], [.9, .0146], [.965, .0100], [1, .0036]];
  for (const e of [1, -1]) {
    const rows = chord.map(([t, c], i) => { const r = t * R, b = Math.min(0.62, Math.atan(P / (2 * PI * Math.max(r, .012)))) * Math.min(1, 0.35 + t * 3), th = Math.max(.0008, c * mix(.13, .06, t)) / 2, row = []; for (let k = 0; k < 10; k++) { const a = 2 * PI * k / 10, u = cos(a) * c / 2, v = sin(a) * th, y = u * cos(b) + v * sin(b), z = -u * sin(b) + v * cos(b), nu = cos(a) / (c / 2), nv = sin(a) / th, l = hypot(nu, nv); row.push(m.put([e * r, e * s * y, -.0452 + z], [0, e * s * (nu * cos(b) + nv * sin(b)) / l, (-nu * sin(b) + nv * cos(b)) / l])); } return row; });
    for (let i = 1; i < rows.length; i++) for (let k = 0; k < 10; k++) { const j = (k + 1) % 10; m.quad(rows[i - 1][k], rows[i - 1][j], rows[i][j], rows[i][k]); }
  }
  return m.lathe([0, 0, 0], [[.0040, -.0405], [.0074, -.0410], [.0078, -.0420], [.0078, -.0478], [.0070, -.0490], [.0040, -.0492]], { n: 18 });
};

// ---------- the landing mat ----------
K.matShape = () => {
  const m = new Mesh(), ring = (a, b, z, c) => m.paint(c, 0.9).lathe([0, 0, 0], [[a, z + .0004], [a, z], [b, z], [b, z + .0004]], { n: 64, s: 1 });
  m.paint([44, 47, 51], 0.92).lathe([0, 0, 0], [[0, -.0040], [.448, -.0040], [.452, -.0030], [.452, 0]], { n: 64 }); ring(.398, .416, -.0044, [232, 233, 230]);
  m.paint([232, 233, 230], 0.9); m.box([0, .078, -.0042], [.250, .038, .0006], .0001).box([0, -.078, -.0042], [.250, .038, .0006], .0001).box([0, 0, -.0042], [.038, .120, .0006], .0001); return m;
};

const SKIN = [205, 156, 124];
// ---------- the person: about 1.75 m, face centred at 1.6 m, which is what the Pi's camera looks for ----------
// Each limb moves on its own: 0 body, 1 head, then thigh, shin, upper arm, forearm for the left (2-5) and right (6-9).
K.JOINTS = { neck: [0, 0, -1.49], hip: [0, .088, -.915], knee: [.006, .092, -.500], shoulder: [-.004, .170, -1.395], elbow: [-.012, .214, -1.115] };
K.personShape = small => lightly(small, () => {
  const m = new Mesh(), SHIRT = [222, 164, 52], PANTS = [44, 54, 76], HAIR = [46, 33, 26], SHOE = [236, 236, 232], cloth = 0.92, J = K.JOINTS;
  const tube = (pts, o) => m.sweep(curve(pts.map(([p, w, h]) => ({ p, w, h })), 3), { n: 18, e: 2.2, up: [1, 0, 0], ...o });
  m.bone = 0; m.paint(PANTS, cloth); tube([[[-.003, 0, -.940], .118, .092], [[-.006, 0, -.975], .153, .109], [[-.004, 0, -1.020], .143, .100]]);
  m.paint([32, 28, 26], 0.5); tube([[[-.004, 0, -1.012], .149, .105], [[-.004, 0, -1.040], .148, .104]]);
  m.paint(SHIRT, cloth); tube([[[-.004, 0, -.968], .158, .116], [[-.004, 0, -1.020], .153, .112], [[-.004, 0, -1.100], .144, .107], [[0, 0, -1.200], .152, .115], [[.002, 0, -1.300], .164, .121], [[-.002, 0, -1.380], .168, .110], [[-.006, 0, -1.428], .142, .090], [[-.008, 0, -1.460], .094, .070], [[-.008, 0, -1.478], .064, .061]], { n: 28, e: 2.35 });
  m.paint(SKIN, 0.6); tube([[[-.012, 0, -1.445], .056, .058], [[-.006, 0, -1.490], .052, .055], [[.002, 0, -1.540], .053, .057]]);
  for (const s of [-1, 1]) {
    const o = s < 0 ? 2 : 6, y = v => s * v; m.bone = o; m.paint(PANTS, cloth);
    tube([[[-.003, y(.070), -.985], .070, .086], [[.001, y(.080), -.905], .083, .101], [[.004, y(.087), -.810], .080, .091], [[.006, y(.091), -.700], .072, .080], [[.007, y(.092), -.560], .061, .067], [[.006, y(.092), -.495], .058, .064]], { round: true });
    m.bone = o + 1; tube([[[.006, y(.092), -.545], .050, .056], [[.006, y(.092), -.500], .0575, .0635], [[-.002, y(.093), -.380], .056, .063], [[-.008, y(.094), -.200], .050, .056], [[-.008, y(.094), -.095], .049, .056], [[-.008, y(.094), -.075], .050, .057]], { round: true });
    m.paint(SHOE, 0.55); tube([[[-.088, y(.095), -.034], .034, .030], [[-.050, y(.095), -.045], .041, .044], [[.020, y(.098), -.045], .044, .043], [[.090, y(.101), -.034], .047, .031], [[.150, y(.102), -.026], .040, .022]], { up: [0, 0, -1], round: true, e: 2.6 }); m.paint([58, 60, 64], 0.8).box([.034, y(.099), -.008], [.262, .086, .016], .006);
    m.bone = o + 2; m.paint(SHIRT, cloth); tube([[[-.006, y(.098), -1.426], .032, .054], [[-.005, y(.140), -1.415], .044, .057], [[-.004, y(.170), -1.386], .048, .056], [[-.005, y(.188), -1.325], .047, .053], [[-.008, y(.200), -1.215], .048, .053]], { round: true }); m.paint(SKIN, 0.6); tube([[[-.008, y(.202), -1.230], .040, .043], [[-.012, y(.214), -1.115], .035, .037]], { round: true });
    m.bone = o + 3; tube([[[-.012, y(.214), -1.115], .035, .037], [[-.006, y(.222), -1.020], .034, .038], [[.006, y(.229), -.900], .025, .028], [[.010, y(.231), -.865], .023, .028]], { round: true });
    tube([[[.012, y(.232), -.850], .018, .028], [[.018, y(.232), -.805], .018, .038], [[.026, y(.229), -.755], .016, .034], [[.032, y(.225), -.715], .012, .026]], { round: true }); tube([[[.034, y(.227), -.835], .011, .011], [[.058, y(.222), -.800], .010, .010], [[.066, y(.218), -.772], .008, .008]], { round: true, n: 10 });
  }

  // Head: skin below the hairline, hair above it, the face drawn on.
  m.bone = 1; const C = [.004, 0, -1.622], A = [.092, .076, .118], cols = few(72), line = a => { const t = Math.abs(a); return .82 + .05 * sin(a * 2 + .6) + .50 * smooth(.52, 1.0, t) + .30 * smooth(1.05, 1.32, t) - .16 * smooth(1.34, 1.5, t) + .72 * smooth(1.6, 2.3, t); }, F = PIC.face, dent = (y, z, a, b, u, v) => Math.exp(-(((y - a) / u) ** 2) - ((z - b) / v) ** 2);
  const skull = (f, a, grow) => {
    const d = [sin(f) * cos(a), sin(f) * sin(a), -cos(f)], low = Math.max(0, d[2]), y = C[1] + d[1] * (A[1] + grow) * (1 - .30 * low * low), z = C[2] + d[2] * (A[2] + grow); let x = C[0] + d[0] * (A[0] + grow) * (1 - .10 * low * low);
    if (d[0] > 0) x += smooth(0, .4, d[0]) * (.0205 * Math.exp(-((y / (.0085 + .004 * smooth(-1.625, -1.592, z))) ** 2)) * smooth(-1.648, -1.594, z) ** 1.3 * (1 - smooth(-1.592, -1.578, z)) - .0055 * (dent(y, z, .0315, -1.628, .016, .013) + dent(y, z, -.0315, -1.628, .016, .013)) + .0035 * dent(y, z, 0, -1.556, .021, .008) + .004 * dent(y, z, 0, -1.521, .020, .012));     // nose, eye sockets, lips, chin
    return [x, y, z];
  };
  const cap = (from, to, rows, grow, uv, shade) => { rows = few(rows, 2); const g = []; for (let i = 0; i <= rows; i++) { const w = []; for (let k = 0; k <= cols; k++) { const a = -PI + 2 * PI * k / cols, f0 = from(a), f = mix(f0, to(a), i / rows), e = .02, G = grow(i / rows, a), p = skull(f, a, G), u = sub(skull(f + e, a, grow(Math.min(1, i / rows + .05), a)), skull(f - e, a, grow(Math.max(0, i / rows - .05), a))), v = sub(skull(f, a + e, G), skull(f, a - e, G)); let n = unit(cross(u, v)); if (dot(n, sub(p, C)) < 0) n = mul(n, -1); if (f < .03) n = [0, 0, -1]; if (f > PI - .03) n = [0, 0, 1]; if (shade) m.paint(shade(i / rows, a), .82); w.push(m.put(p, n, uv && uv(p, a))); } g.push(w); } for (let i = 0; i < rows; i++) for (let k = 0; k < cols; k++) m.quad(g[i][k], g[i][k + 1], g[i + 1][k + 1], g[i + 1][k]); };
  m.paint([255, 255, 255], 0.58); cap(a => line(a) - .12, () => PI, 34, () => 0, (p, a) => { const back = cos(a) < 0.12, u = back ? (p[1] > 0 ? 1 : 0) : Math.max(0, Math.min(1, .5 + p[1] / .172)); return [mix(F[0] + 2, F[2] - 2, u), mix(F[1] + 2, F[3] - 2, Math.max(0, Math.min(1, (p[2] + 1.725) / .230)))]; });
  const strand = (t, a) => sin(a * 17 + 5 * sin(a * 3 + t * 2) + t * 4), hair = (t, a) => HAIR.map(c => c * (1 + .28 * strand(t, a) * (0.3 + t) + .25 * (1 - t))), thick = (t, a) => .0225 - .0125 * t * t + .008 * Math.exp(-(((Math.abs(a) - .15) / .75) ** 2)) * t * (1.25 - t) * 2 + .0016 * strand(t, a) * t;
  cap(() => 0, line, 16, thick, null, hair); cap(line, a => line(a) + .035, 2, (t, a) => thick(1, a) * (1 - t) ** .6 - .001 * t, null, hair);
  m.paint(SKIN, 0.58); for (const s of [-1, 1]) m.ball([-.004, s * .0755, -1.612], [.017, .009, .030], 10);
  return m.nooks(.014, .22, 0.8);
});

// ---------- the sheet with the battery's label, the Pixhawk's and GPS's markings and the face ----------
K.sheet = () => {
  const c = document.createElement('canvas'); c.width = c.height = 512; const g = c.getContext('2d'); g.fillStyle = '#fff'; g.fillRect(0, 0, 512, 512); const box = (n, fn) => { const [l, t, r, b] = PIC[n]; g.save(); g.beginPath(); g.rect(l, t, r - l, b - t); g.clip(); g.translate(l, t); fn(r - l, b - t); g.restore(); };
  g.textAlign = 'center'; g.textBaseline = 'middle'; const font = (s, w = 800) => { g.font = `${w} ${s}px system-ui, "Segoe UI", sans-serif`; };
  box('battery', (w, h) => {
    g.fillStyle = '#101014'; g.fillRect(0, 0, w, h); ['#c65a7e', '#5a3f7a', '#b5537c', '#8d4a9c', '#c65a7e', '#5a3f7a'].forEach((k, i) => { g.fillStyle = k; g.fillRect(38 + i * 10 + (i > 2 ? 12 : 0), 0, 1.6, h); }); g.fillStyle = '#e8a13a'; g.fillRect(114, 0, 4, h);
    g.strokeStyle = 'rgba(235,205,195,.55)'; g.lineWidth = 1.1; for (let i = 0; i < 22; i++) { g.beginPath(); g.moveTo(160 + i * 4.2, 0); g.lineTo(128 + i * 4.2, h); g.stroke(); }
    font(46, 900); g.lineWidth = 7; g.strokeStyle = '#eec24a'; g.lineJoin = 'round'; g.strokeText('3S 2500', 300, h * .52, 176); g.fillStyle = '#d3203a'; g.fillText('3S 2500', 300, h * .52, 176); font(14, 600); g.fillStyle = '#e9d9d2'; g.fillText('11.1 V   60C', 300, h * .84);
  });
  box('pixhawk', (w, h) => { g.fillStyle = '#fff'; g.fillRect(0, 0, w, h); g.fillStyle = '#23262b'; font(26, 800); g.fillText('PIXHAWK', w / 2, h * .54); font(15, 600); g.fillText('6C Mini', w / 2, h * .70); g.beginPath(); g.moveTo(w / 2, h * .10); g.lineTo(w / 2 + 15, h * .30); g.lineTo(w / 2, h * .25); g.lineTo(w / 2 - 15, h * .30); g.fill(); });
  box('gps', (w, h) => { g.fillStyle = '#0e0f11'; g.fillRect(0, 0, w, h); g.fillStyle = '#e8ebee'; g.beginPath(); g.moveTo(w / 2, 14); g.lineTo(w / 2 + 22, 50); g.lineTo(w / 2, 41); g.lineTo(w / 2 - 22, 50); g.fill(); font(30, 800); g.fillText('M10', w / 2, 84); });
  g.fillStyle = `rgb(${SKIN})`; g.fillRect(0, 312, 178, 200); box('face', (w, h) => {
    const Y = z => (z + 1.725) / .230 * h, X = y => (.5 + y / .172) * w, soft = (x, y, r, k) => { const s = g.createRadialGradient(x, y, 0, x, y, r); s.addColorStop(0, k); s.addColorStop(1, k.replace(/[\d.]+\)$/, '0)')); g.fillStyle = s; g.fillRect(x - r, y - r, 2 * r, 2 * r); };
    for (const s of [-1, 1]) {
      const x = X(s * .0315), y = Y(-1.626); soft(X(s * .042), Y(-1.590), 24, 'rgba(226,120,96,.30)'); soft(x, y - 2, 19, 'rgba(150,96,70,.42)');
      g.fillStyle = '#fbf7f2'; g.beginPath(); g.ellipse(x, y, 11.5, 6.8, 0, 0, 7); g.fill(); g.fillStyle = '#4a3222'; g.beginPath(); g.arc(x, y - .4, 5.9, 0, 7); g.fill(); g.fillStyle = '#120c08'; g.beginPath(); g.arc(x, y - .4, 3.1, 0, 7); g.fill(); g.fillStyle = '#fff'; g.beginPath(); g.arc(x + 2, y - 2.6, 1.5, 0, 7); g.fill();
      g.strokeStyle = '#3a261a'; g.lineCap = 'round'; g.lineWidth = 3; g.beginPath(); g.ellipse(x, y + 1, 12.5, 8.6, 0, PI * 1.08, PI * 1.92); g.stroke(); g.lineWidth = 5.5; g.strokeStyle = 'rgba(52,34,24,.9)'; g.beginPath(); g.moveTo(X(s * .0155), Y(-1.647)); g.quadraticCurveTo(X(s * .033), Y(-1.656), X(s * .050), Y(-1.645)); g.stroke();
    }
    soft(X(0), Y(-1.581), 15, 'rgba(168,92,64,.45)'); g.strokeStyle = '#9c4c40'; g.lineWidth = 4.2; g.beginPath(); g.moveTo(X(-.0225), Y(-1.5585)); g.quadraticCurveTo(X(0), Y(-1.5500), X(.0225), Y(-1.5585)); g.stroke(); soft(X(0), Y(-1.541), 14, 'rgba(180,104,76,.35)');
  });
  return c;
};
})();
