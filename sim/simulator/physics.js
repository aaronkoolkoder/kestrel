// How the drone moves: motors, props, battery, weight and balance, wind, ground.
// World axes: north, east, down (metres). Body axes: forward, right, down. Same as PX4.
(function () {
const K = globalThis.Kestrel = globalThis.Kestrel || {};
const G = K.G = 9.80665;

// ---------- small maths ----------
const clamp = K.clamp = (v, lo, hi) => v < lo ? lo : v > hi ? hi : v;
K.lerpTable = (tab, x) => {
  if (x <= tab[0][0]) return tab[0][1];
  for (let i = 1; i < tab.length; i++) if (x <= tab[i][0]) {
    const [x0, y0] = tab[i - 1], [x1, y1] = tab[i];
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
  }
  return tab[tab.length - 1][1];
};
// quaternions [w, x, y, z], body -> world
K.qmul = (a, b) => [
  a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
  a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
  a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
  a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
K.qinv = q => [q[0], -q[1], -q[2], -q[3]];
K.qnorm = q => { const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1; return [q[0] / n, q[1] / n, q[2] / n, q[3] / n]; };
K.qrot = (q, v) => {                    // body vector -> world
  const [w, x, y, z] = q, tx = 2 * (y * v[2] - z * v[1]), ty = 2 * (z * v[0] - x * v[2]), tz = 2 * (x * v[1] - y * v[0]);
  return [v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx];
};
K.qrotInv = (q, v) => K.qrot([q[0], -q[1], -q[2], -q[3]], v);
K.euler = q => [
  Math.atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2])),
  Math.asin(clamp(2 * (q[0] * q[2] - q[3] * q[1]), -1, 1)),
  Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]))];
K.fromEuler = (r, p, y) => {
  const cr = Math.cos(r / 2), sr = Math.sin(r / 2), cp = Math.cos(p / 2), sp = Math.sin(p / 2), cy = Math.cos(y / 2), sy = Math.sin(y / 2);
  return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy];
};
K.wrap = a => { a = (a + Math.PI) % (2 * Math.PI); return (a < 0 ? a + 2 * Math.PI : a) - Math.PI; };

// Repeatable random numbers, so the same settings always give the same flight.
K.Rng = class {
  constructor(seed) { this.s = (seed * 2654435761) >>> 0; this.spare = null; }
  next() {
    let t = this.s = (this.s + 0x6D2B79F5) >>> 0;
    t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  gauss() {
    if (this.spare !== null) { const s = this.spare; this.spare = null; return s; }
    const r = Math.sqrt(-2 * Math.log(1 - this.next())), a = 2 * Math.PI * this.next();
    this.spare = r * Math.sin(a); return r * Math.cos(a);
  }
};

// ---------- wind: a steady part plus gusts that come and go ----------
K.Wind = class {
  constructor(rng, speed = 0, fromDeg = 0) { this.rng = rng; this.gust = [0, 0, 0]; this.set(speed, fromDeg); }
  set(speed, fromDeg) {
    this.speed = speed; const a = (fromDeg + 180) * Math.PI / 180;
    this.mean = [speed * Math.cos(a), speed * Math.sin(a), 0];
    this.sigma = [0.22 * speed, 0.22 * speed, 0.08 * speed];
  }
  step(dt) {
    const v = [0, 0, 0];
    for (let i = 0; i < 3; i++) {
      const tau = i < 2 ? 1.5 : 0.8;
      this.gust[i] += -this.gust[i] * dt / tau + this.sigma[i] * Math.sqrt(2 * dt / tau) * this.rng.gauss();
      v[i] = this.mean[i] + this.gust[i];
    }
    return v;
  }
};

// ---------- battery ----------
K.Battery = class {
  constructor(d, soc = 1) { this.d = d; this.soc = soc; this.slow = 0; this.current = d.electronics; this.volts = this.rest(); }
  rest() { return 3 * K.lerpTable(this.d.ocv, this.soc); }
  // Charge level that gives this resting voltage (whole pack).
  static socFromRest(d, volts) {
    let lo = 0, hi = 1;
    for (let i = 0; i < 30; i++) { const m = (lo + hi) / 2; if (3 * K.lerpTable(d.ocv, m) < volts) lo = m; else hi = m; }
    return (lo + hi) / 2;
  }
  step(dt, amps) {
    const d = this.d;
    this.current = amps + d.electronics;
    this.soc = Math.max(0, this.soc - this.current * dt / 3600 / d.capacity);
    this.slow += (this.current * d.R1 - this.slow) * dt / d.tau1;
    // Nearly empty cells lose their grip: resistance climbs steeply below ~8%.
    const R0 = d.R0 * (1 + 1.5 * Math.max(0, 1 - this.soc / 0.08));
    this.volts = Math.max(0, this.rest() - this.slow - this.current * R0);
  }
};

// ---------- the drone ----------
const SX = [1, -1, 1, -1], SY = [1, -1, -1, 1], SPIN = [1, 1, -1, -1];   // spin +1 = twists the frame clockwise

K.Drone = class {
  constructor(d, o = {}) {
    this.d = d; this.rng = o.rng || new K.Rng(1);
    this.pwm = [o.pwmMin || 1175, o.pwmMax || 2000];
    this.p = [0, 0, -d.legs]; this.v = [0, 0, 0]; this.q = [1, 0, 0, 0]; this.w = [0, 0, 0];
    this.n = [0, 0, 0, 0];                       // prop speeds, rad/s
    this.amps = [0, 0, 0, 0]; this.thrust = [0, 0, 0, 0];
    this.battery = new K.Battery(d.battery, o.charge === undefined ? 1 : o.charge);
    this.water = o.water || 0;                   // kg
    this.baseMass = (o.mass || d.mass) + (o.pumpCell === false ? 0 : d.pumpCell);
    this.packShift = o.packShift || [0, 0];      // battery moved forward / right, m
    this.wobble = o.wobble === undefined ? 1 : o.wobble;   // small random twisting, as in the real hovers
    this.twist = [0, 0, 0];
    this.motorOk = [1, 1, 1, 1]; this.powered = true;   // 1 = healthy, 0.8 = 20% of its lift lost, 0 = dead
    this.crashed = false; this.crashWhy = ''; this.onGround = true; this.acc = [0, 0, 0];
    this.balance();
  }

  balance() {
    const d = this.d, w = d.water.at, M = this.baseMass + this.water, pk = d.packMass, s = this.packShift;
    this.M = M;
    this.cg = [(this.water * w[0] + pk * s[0]) / M, (this.water * w[1] + pk * s[1]) / M];
    const mu = this.water * this.baseMass / M;   // the water adds to the resistance to turning
    this.I = [d.inertia[0] + mu * w[1] * w[1] + pk * s[1] * s[1], d.inertia[1] + mu * w[0] * w[0] + pk * s[0] * s[0],
              d.inertia[2] + mu * (w[0] * w[0] + w[1] * w[1]) + pk * (s[0] * s[0] + s[1] * s[1])];
  }

  crash(why) { if (!this.crashed) { this.crashed = true; this.crashWhy = why; } }

  // u: four motor commands 0-1 from the flight controller, or null when disarmed. wind: air velocity (world).
  step(dt, u, wind) {
    const d = this.d, m = d.motor, V = this.battery.volts, q = this.q;
    let drawn = 0, Fx = 0, Fy = 0, Fz = 0, Mx = 0, My = 0, Mz = 0;
    const airB = K.qrotInv(q, [this.v[0] - wind[0], this.v[1] - wind[1], this.v[2] - wind[2]]);   // our speed through the air
    const w = this.w, high = Math.max(0.03, -this.p[2] + 0.045);      // height of the props
    const hug = this.p[2] < -1 ? 1 : 1 / (1 - Math.min(0.13, (m.radius / (4 * high)) ** 2));      // extra lift close to the ground
    for (let i = 0; i < 4; i++) {
      // ESC and motor: throttle -> voltage -> current -> prop speed. Cheap ESCs can push but not brake.
      const pwm = u && this.powered && !this.crashed && this.motorOk[i] ? this.pwm[0] + u[i] * (this.pwm[1] - this.pwm[0]) : 1000;
      const duty = clamp(((pwm - 1000) / 1000 - m.dead) / (1 - m.dead), 0, 1);
      const n = this.n[i], A = duty > 0 ? Math.max(0, (duty * V - m.ke * n) / m.R) : 0;
      this.amps[i] = duty * A; drawn += duty * A;
      const drag = m.kq * n * n + (n > 1 ? m.ke * m.idle : 0);
      this.n[i] = Math.max(0, n + dt * (m.ke * A - drag) / m.J);

      const rx = SX[i] * d.arm - this.cg[0], ry = SY[i] * d.arm - this.cg[1], rz = -0.02;
      const ax = airB[0] + w[1] * rz - w[2] * ry, ay = airB[1] + w[2] * rx - w[0] * rz, az = airB[2] + w[0] * ry - w[1] * rx;
      const T = n > 5 ? m.kf * n * n * clamp(1 + m.climb * az / n, 0.3, 1.35) * hug * this.motorOk[i] : 0;   // az < 0 when climbing
      this.thrust[i] = T;
      const hx = -m.side * n * ax, hy = -m.side * n * ay;
      Fx += hx; Fy += hy; Fz -= T;
      Mx += -ry * T - rz * hy; My += rx * T + rz * hx;
      Mz += rx * hy - ry * hx + SPIN[i] * m.ke * A;            // the frame twists against the motor
    }
    this.battery.step(dt, drawn);
    const vs = Math.hypot(airB[0], airB[1], airB[2]), k = 0.5 * 1.27 * d.dragArea * vs;
    Fx -= k * airB[0]; Fy -= k * airB[1]; Fz -= k * airB[2];

    // Small random twisting: gusts and prop wash. Sized so the simulated hover wobbles like the logged ones.
    if (this.wobble && !this.onGround) {
      const tau = d.twistTime, s = this.wobble * Math.sqrt(2 * dt / tau);
      for (let i = 0; i < 3; i++) this.twist[i] += -this.twist[i] * dt / tau + (i < 2 ? d.twist[0] : d.twist[1]) * s * this.rng.gauss();
      Mx += this.twist[0]; My += this.twist[1]; Mz += this.twist[2];
    }

    let F = K.qrot(q, [Fx, Fy, Fz]); F[2] += this.M * G;

    // Ground: four feet, plus the prop tips and the GPS on its mast if it tips over.
    this.onGround = false;
    if (this.p[2] > -0.6) {
      const hit = (bx, by, bz, prop) => {
        const r = K.qrot(q, [bx, by, bz]), z = this.p[2] + r[2];
        if (z <= 0) return;
        const vb = K.qrot(q, [w[1] * bz - w[2] * by, w[2] * bx - w[0] * bz, w[0] * by - w[1] * bx]);
        const vx = this.v[0] + vb[0], vy = this.v[1] + vb[1], vz = this.v[2] + vb[2];
        const N = Math.max(0, 900 * z + 30 * vz), grip = Math.min(0.6 * N / (Math.hypot(vx, vy) + 1e-3), 25);
        const f = [-grip * vx, -grip * vy, -N], fb = K.qrotInv(q, f);
        F[0] += f[0]; F[1] += f[1]; F[2] += f[2];
        Mx += by * fb[2] - bz * fb[1]; My += bz * fb[0] - bx * fb[2]; Mz += bx * fb[1] - by * fb[0];
        this.onGround = true;
        if (vz > 3) this.crash('hit the ground too hard');
        if (prop && this.n[0] + this.n[1] + this.n[2] + this.n[3] > 200) this.crash('tipped over, a prop hit the ground');
      };
      const a = d.feet, b = d.arm + 0.09;
      for (let i = 0; i < 4; i++) { hit(SX[i] * a, SY[i] * a, d.legs, false); hit(SX[i] * b, SY[i] * b, -0.045, true); }
      hit(-0.044, 0.044, -0.127, false);
    }

    const I = this.I, Lz = -m.J * (this.n[0] + this.n[1] - this.n[2] - this.n[3]);     // spinning props resist tilting
    const dw = [
      (Mx - (I[2] - I[1]) * w[1] * w[2] - w[1] * Lz) / I[0],
      (My - (I[0] - I[2]) * w[2] * w[0] + w[0] * Lz) / I[1],
      (Mz - (I[1] - I[0]) * w[0] * w[1]) / I[2]];
    for (let i = 0; i < 3; i++) {
      this.acc[i] = F[i] / this.M; this.v[i] += this.acc[i] * dt; this.p[i] += this.v[i] * dt;
      this.w[i] = clamp(w[i] + dw[i] * dt, -35, 35);
    }
    const h = dt / 2, dq = K.qmul(q, [0, w[0] * h, w[1] * h, w[2] * h]);
    this.q = K.qnorm([q[0] + dq[0], q[1] + dq[1], q[2] + dq[2], q[3] + dq[3]]);
  }

  height() { return -this.p[2] - this.d.legs; }
  lift() { return this.thrust[0] + this.thrust[1] + this.thrust[2] + this.thrust[3]; }
};
})();
