// The Raspberry Pi: finds faces, turns the drone to them, follows, sprays. Same rules and numbers as
// vision/detectors.py, vision/aim.py, flight/turret.py and flight/face_follow.py. The camera picture is
// replaced by geometry: where the face would land in the 640x480 frame and how many pixels wide it is.
(function () {
const K = globalThis.Kestrel = globalThis.Kestrel || {}, { clamp, wrap, qrot, qrotInv } = K;
const DEG = 180 / Math.PI, W = 640, H = 480, F = 320, RATE = 15, SEE = 0.108;    // SEE: camera 60 ms + detector 48 ms
const FACE = 0.16, wrapDeg = a => wrap(a / DEG) * DEG;

// Someone standing in the field. walk: 'still', 'side', 'away', 'circle'
K.Person = class {
  constructor(n = 2.2, e = 0) { this.home = [n, e]; this.p = [n, e]; this.walk = 'still'; this.t = 0; this.facing = Math.PI; this.looking = true; }
  step(dt, drone) {
    this.t += dt; const v = 0.7, h = this.home, t = this.t, p = this.p, gap = (n, e) => Math.hypot(n - drone.p[0], e - drone.p[1]);
    const go = (n, e) => { const d = [n - p[0], e - p[1]], L = Math.hypot(...d), s = Math.min(1, v * dt / (L || 1)), a = p[0] + d[0] * s, b = p[1] + d[1] * s; if (gap(a, b) > 1 || gap(a, b) > gap(...p)) { p[0] = a; p[1] = b; } };   // stops a metre short: nobody walks into the props
    if (this.walk === 'side') go(h[0], h[1] + 2.2 * Math.sin(t * 0.32)); else if (this.walk === 'away') go(h[0] + 3 - 3 * Math.cos(t * 0.23), h[1]);
    else if (this.walk === 'circle') go(2.4 * Math.cos(t * 0.29), 2.4 * Math.sin(t * 0.29)); else { h[0] = p[0]; h[1] = p[1]; this.t = 0; }
    const want = Math.atan2(drone.p[1] - p[1], drone.p[0] - p[0]) + (this.looking ? 0 : Math.PI); this.facing = wrap(this.facing + clamp(wrap(want - this.facing), -3 * dt, 3 * dt));
  }
};

const ORDER = (() => { const m = [160, 0, 320].map(x => [x, 120]), o = []; for (const x of [160, 0, 320]) for (const y of [0, 240]) o.push(...m, [x, y]); return o; })();

K.Pi = class {
  constructor(rng) { this.rng = rng; this.job = 'turret'; this.pump = false; this.sprays = 0; this.spray = 0; this.reset(); }
  reset() { this.past = []; this.next = 0; this.tracked = this.lost = this.fresh = null; this.misses = this.n = this.searched = 0; this.box = null; this.head = null; this.rate = 0; this.streak = 0; this.fired = -9; this.hold = null; this.dist = null; this.vx = 0; this.seen = -9; this.yaw = 0; this.status = 'looking'; }
  use(job) { if (job !== this.job) { this.job = job; this.reset(); } }        // the switch on the radio picks the program

  // Where the person's face really is in the picture, or null when the camera can't see it.
  static frame(drone, who) {
    if (!who) return null; const tilt = K.drone.camera.tiltDown / DEG, c = [0, 1, 2].map(i => drone.p[i] + qrot(drone.q, K.drone.camera.at)[i]);
    const b = qrotInv(drone.q, [who.p[0] - c[0], who.p[1] - c[1], -1.6 - c[2]]), z = b[0] * Math.cos(tilt) + b[2] * Math.sin(tilt), y = b[2] * Math.cos(tilt) - b[0] * Math.sin(tilt);
    if (z < 0.25) return null; const f = { u: W / 2 + F * b[1] / z, v: H / 2 + F * y / z, w: F * FACE / z, d: z };
    const turned = Math.abs(wrap(Math.atan2(c[1] - who.p[1], c[0] - who.p[0]) - who.facing)); if (turned > 1.05 || f.u < 0 || f.u > W || f.v < 0 || f.v > H) return null; return f;
  }

  // One detector run: needs a face about 10 pixels wide in the image it looks at.
  look(f, view) {
    if (!f || this.rng.next() < 0.03) return null; const px = view === 'full' ? f.w / 2 : f.w; if (px < 10) return null;
    if (view !== 'full') { const [x, y] = view; if (f.u - f.w / 2 < x || f.u + f.w / 2 > x + 320 || f.v - f.w * 0.65 < y || f.v + f.w * 0.65 > y + 240) return null; }
    const j = 0.75; return { u: f.u + j * this.rng.gauss(), v: f.v + j * this.rng.gauss(), w: f.w + j * this.rng.gauss() };
  }
  close(f, c) { return this.look(f, [clamp(c.u - 160, 0, 320), clamp(c.v - 120, 0, 240)]) ; }
  find(f) {
    this.n++;
    if (this.tracked) return (this.tracked.w < 0.2 * W ? this.close(f, this.tracked) : this.look(f, 'full')) || (this.n % 5 === 0 ? this.look(f, 'full') : null);
    if (this.fresh) { const g = this.close(f, this.fresh); if (!g) { this.fresh = null; return null; } this.fresh = { ...g, k: this.fresh.k + 1 }; return this.fresh.k >= 3 ? g : null; }
    if (this.lost && this.n - this.lost.n > 30) this.lost = null;
    const i = this.searched++, got = i % 2 ? (this.lost ? this.close(f, this.lost) : this.look(f, ORDER[(i >> 1) % ORDER.length])) : this.look(f, 'full');
    if (!got) return null; if (this.lost && Math.abs(got.u - this.lost.u) < 0.3 * W) return got;
    this.fresh = { ...got, k: 1 }; return null;
  }
  focus(b) { if (b) { this.tracked = b; this.misses = 0; this.searched = 0; this.fresh = this.lost = null; } else if (++this.misses >= 15 && this.tracked) { this.lost = { ...this.tracked, n: this.n }; this.tracked = null; } }

  // Steer by compass heading, so the camera delay doesn't make it overshoot (aim.HeadingTracker).
  turn(bearing, then, now, tf, t, max, band) {
    if (bearing !== null) {
      const seen = then + bearing; let v = this.head && tf - this.head.t > 0 && tf - this.head.t < 0.5 ? wrapDeg(seen - this.head.a) / (tf - this.head.t) : null;
      if (v !== null && Math.abs(v) <= 2 * max) this.rate += 0.3 * (clamp(v, -max, max) - this.rate); else this.rate = 0; this.head = { a: seen, t: tf };
    } else if (!this.head || t - this.head.t > 1.5) { this.head = null; this.rate = 0; return 0; }
    const e = wrapDeg(this.head.a + this.rate * (t - this.head.t) - now); if (Math.abs(e) <= band && Math.abs(this.rate) < 2) return 0; return clamp(this.rate + 1.5 * e, -max, max);
  }

  // Runs 50 times a second; does a camera frame whenever one is due.
  step(t, sim, who) {
    const d = sim.drone, fc = sim.fc; this.past.push({ t, f: K.Pi.frame(d, who), yaw: K.euler(d.q)[2] * DEG }); if (this.past.length > 20) this.past.shift();
    if (this.spray > 0) this.spray -= 0.02;
    if (t < this.next) return; this.next = Math.max(this.next + 1 / RATE, t - 0.05);
    const at = s => { let r = this.past[0]; for (const x of this.past) if (x.t <= s) r = x; return r; }, now = this.past[this.past.length - 1].yaw, tf = t - 0.098, on = fc.mode === 'OFFBOARD';
    const b = this.box = this.find(at(t - SEE).f); this.focus(b); const est = fc.est ? fc.est.p : [0, 0, 0];
    if (this.job === 'turret') {
      const err = b ? (b.u - W / 2) / (W / 2) + 0.022 : null, dist = b ? FACE * F / b.w : null;
      this.yaw = this.turn(err === null ? null : Math.atan(err) * DEG, at(tf).yaw, now, tf, t, 30, 0.5); this.range = dist;
      const good = err !== null && Math.abs(err) <= 0.05 && dist <= 3; this.streak = good ? this.streak + 1 : 0;
      if (this.pump && on && fc.armed && d.water > 0 && this.streak >= 8 && t - this.fired >= 1.5) { this.fired = t; this.streak = 0; this.spray = 0.3; this.sprays++; }
      if (on) { if (!this.hold) this.hold = [...est]; } else this.hold = null;
      fc.offboard = { type: 'hold', p: this.hold || [...est], yr: this.hold ? this.yaw / DEG : 0 };
      this.status = !b ? (this.yaw ? 'lost the face, still turning' : 'looking for a face') : this.spray > 0 ? 'spraying' : dist > 3 ? 'locked on, too far to spray' : this.pump ? 'locked on' : 'locked on (pump unplugged)';
    } else {
      let vx = 0, bear = null;
      if (b) {
        this.seen = t; bear = Math.atan((b.u - W / 2) / (W / 2)) * DEG; const m = FACE * F / b.w; this.dist = this.dist === null ? m : this.dist + 0.4 * (m - this.dist);
        const gap = this.dist - 2.5; if (Math.abs(gap) > 0.15 && Math.abs(bear) < 15) vx = clamp(gap, -0.3, 0.5);
      } else if (t - this.seen < 0.3) vx = this.vx; else this.dist = null;
      this.vx = vx; this.range = this.dist; this.yaw = this.turn(bear, at(tf).yaw, now, tf, t, 45, 1); fc.offboard = { type: 'vel', v: [vx, 0, 0], yr: this.yaw / DEG };
      this.status = !b ? 'looking for a face' : vx > 0 ? 'following: moving closer' : vx < 0 ? 'following: backing off' : 'following: right distance';
    }
    fc.offboardAge = 0;
  }
};

// The water: drops leave the nozzle and fall, slowed a little by the air.
K.Jet = class {
  constructor(rng) { this.rng = rng; this.drops = []; this.hits = { face: 0, body: 0, miss: 0 }; this.last = null; }
  step(dt, drone, on, who) {
    const w = K.drone.water;
    if (on && drone.water > 0) {
      const u = (w.up + 0.5 * this.rng.gauss()) / DEG, s = 0.5 / DEG * this.rng.gauss(), sp = w.speed * (1 + 0.03 * this.rng.gauss()), v = qrot(drone.q, [sp * Math.cos(u), sp * s, -sp * Math.sin(u)]), o = qrot(drone.q, w.nozzle);
      this.drops.push({ p: [0, 1, 2].map(i => drone.p[i] + o[i]), v: v.map((x, i) => x + drone.v[i]), t: 0 }); drone.water = Math.max(0, drone.water - w.flow * dt); drone.balance();
    }
    this.drops = this.drops.filter(d => {
      d.t += dt; const k = 0.12 * dt; for (let i = 0; i < 3; i++) d.v[i] -= d.v[i] * k; d.v[2] += K.G * dt; for (let i = 0; i < 3; i++) d.p[i] += d.v[i] * dt;
      if (who && Math.hypot(d.p[0] - who.p[0], d.p[1] - who.p[1]) < 0.17 && d.p[2] > -1.78 && d.p[2] < 0) { const z = d.p[2] < -1.45 ? 'face' : 'body'; this.hits[z]++; this.last = z; return false; }
      if (d.p[2] > 0 || d.t > 3) { this.hits.miss++; return false; } return true;
    });
  }
};
})();
