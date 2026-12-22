// The flight controller: the parts of PX4 v1.16 that fly this drone, rewritten in JavaScript.
// The maths follows PX4-Autopilot (BSD 3-Clause, (c) PX4 Development Team): sticks -> position ->
// speed -> tilt -> rotation -> motors, plus take-off, landing, hover-throttle and battery estimates.
// Not included: the EKF (replaced by the true state plus small GPS/height wander), Return, geofence.
(function () {
const K = globalThis.Kestrel = globalThis.Kestrel || {};
const { clamp, qmul, qinv, qnorm, qrot, wrap } = K, G = K.G, RAD = Math.PI / 180, EPS = 1.2e-7;
const ok = Number.isFinite, sign = x => x > 0 ? 1 : x < 0 ? -1 : 0;
const expo = (x, e) => (1 - e) * x + e * x * x * x;
const dead = (x, dz) => { const s = clamp(x, -1, 1); return Math.abs(s) <= dz ? 0 : (s - sign(s) * dz) / (1 - dz); };
const lerp = (x, x0, x1, y0, y1) => x <= x0 ? y0 : x >= x1 ? y1 : y0 + (y1 - y0) * (x - x0) / (x1 - x0);

class Smooth {                           // first-order filter
  constructor(v = 0) { this.v = v; }
  tau(x, dt, tau) { this.v += (x - this.v) * dt / (tau + dt); return this.v; }
  hz(x, dt, f) { return this.tau(x, dt, 1 / (2 * Math.PI * f)); }
}
class LowPass2 {                         // second-order Butterworth, as on the gyro
  constructor(fs, f) {
    const o = Math.tan(Math.PI * f / fs), c = 1 + 2 * Math.cos(Math.PI / 4) * o + o * o;
    this.b0 = o * o / c; this.b1 = 2 * this.b0; this.a1 = 2 * (o * o - 1) / c; this.a2 = (1 - 2 * Math.cos(Math.PI / 4) * o + o * o) / c;
    this.d1 = this.d2 = 0;
  }
  step(x) { const d0 = x - this.d1 * this.a1 - this.d2 * this.a2, y = d0 * this.b0 + this.d1 * this.b1 + this.d2 * this.b0; this.d2 = this.d1; this.d1 = d0; return y; }
}

// ---------- motor mixing (checked against 2,900 logged motor commands: identical) ----------
const S = Math.SQRT1_2, MR = [-S, S, S, -S], MP = [S, -S, S, -S], MY = [1, 1, -1, -1], MT = [1, 1, 1, 1];
function excess(v, u, hi) {
  let lo = 0, up = 0;
  for (let i = 0; i < 4; i++) {
    if (u[i] < 0) { const k = -u[i] / v[i]; if (k < lo) lo = k; if (k > up) up = k; }
    if (u[i] > hi) { const k = (hi - u[i]) / v[i]; if (k < lo) lo = k; if (k > up) up = k; }
  }
  return lo + up;
}
function unload(u, v, hi, reduceOnly) {
  let g = excess(v, u, hi);
  if (reduceOnly && g > 0) return;
  for (let i = 0; i < 4; i++) u[i] += g * v[i];
  g = 0.5 * excess(v, u, hi);
  for (let i = 0; i < 4; i++) u[i] += g * v[i];
}
K.mix = (T, r, p, y) => {
  const u = [0, 0, 0, 0];
  for (let i = 0; i < 4; i++) u[i] = T + r * MR[i] + p * MP[i];
  unload(u, MT, 1, true); unload(u, MR, 1); unload(u, MP, 1);
  for (let i = 0; i < 4; i++) u[i] += y * MY[i];
  unload(u, MY, 1.15); unload(u, MT, 1, true);
  for (let i = 0; i < 4; i++) u[i] = clamp(u[i], 0, 1);
  return u;
};

// ---------- smooth speed changes with limited jerk (PX4 VelocitySmoothing) ----------
class VelSmooth {
  constructor() { this.reset(0, 0, 0); this.maxJ = 8; this.maxA = 1; this.maxV = 1; }
  reset(a, v, x) { this.a = a; this.v = v; this.x = x; this.i = { a, v, x }; this.t = 0; this.T1 = this.T2 = this.T3 = 0; this.dir = 0; }
  target(vs) {
    vs = clamp(vs, -this.maxV, this.maxV); this.t = 0; this.i = { a: this.a, v: this.v, x: this.x };
    let vz = this.v;
    if (Math.abs(this.a) > EPS) { const j = -sign(this.a) * this.maxJ, t = -this.a / j; vz = this.v + this.a * t + 0.5 * j * t * t; }
    this.dir = sign(vs - vz) || sign(this.a);
    const J = this.dir * this.maxJ, dv = vs - this.v, a0 = this.a;
    this.T1 = this.T2 = this.T3 = 0;
    if (Math.abs(J) < EPS) return;
    const disc = 2 * a0 * a0 + 4 * J * dv; let T1 = 0;
    if (disc >= 0) {
      const r = Math.sqrt(disc), p = (-a0 + 0.5 * r) / J, m = (-a0 - 0.5 * r) / J;
      if (p >= 0 && a0 / J + p >= 0) T1 = p; else if (m >= 0 && a0 / J + m >= 0) T1 = m;
      const at = a0 + J * T1; if (at > this.maxA) T1 = (this.maxA - a0) / J; else if (at < -this.maxA) T1 = (-this.maxA - a0) / J;
      T1 = Math.max(T1, 0);
    }
    const T3 = Math.max(a0 / J + T1, 0), den = a0 + J * T1;
    const T2 = Math.abs(den) > EPS ? Math.max((-0.5 * T1 * T1 * J - T1 * T3 * J - T1 * a0 + 0.5 * T3 * T3 * J - T3 * a0 + dv) / den, 0) : 0;
    this.T1 = T1; this.T2 = T2; this.T3 = T3;
  }
  step(dt) {
    this.t += dt; let r = this.t, { a, v, x } = this.i;
    const seg = (j, t) => { x += v * t + 0.5 * a * t * t + j * t * t * t / 6; v += a * t + 0.5 * j * t * t; a += j * t; };
    for (const [j, T] of [[this.dir * this.maxJ, this.T1], [0, this.T2], [-this.dir * this.maxJ, this.T3]]) { if (r <= 0) break; const t = Math.min(r, T); seg(j, t); r -= t; }
    if (r > 0) { a = 0; seg(0, r); }
    this.a = a; this.v = v; this.x = x;
  }
}

// ---------- how much throttle does hovering take? (PX4 hover thrust estimator) ----------
class HoverGuess {
  constructor(P) { this.P = P; this.reset(); }
  reset() { this.h = this.P.MPC_THR_HOVER; this.s = 0.01; this.R = 5; this.res = this.sg = this.good = 0; this.air = this.valid = false; }
  step(dt, up, T, v, height, landed) {     // up: vertical acceleration, T: vertical part of the throttle
    if (landed) this.air = false; else if (height > 1) this.air = true;       // it waits until 1 m up
    if (!this.air) { this.valid = false; this.good = 0; return; }
    const P = this.P, Q = 0.0036 * 0.0036 * dt * dt; this.s += Q;
    const H = -G * T / (this.h * this.h), R = this.R * Math.max(1, Math.abs(v[2]) - 1, Math.hypot(v[0], v[1]) - 9), S2 = H * H * this.s + R;
    const miss = () => up - (G * T / this.h - G), e = miss(), k = this.s * H / S2, ratio = e * e / (9 * S2); let left = e;
    if (ratio < 1) {
      this.h = clamp(this.h + k * e, P.MPC_THR_HOVER - P.HTE_THR_RANGE, P.MPC_THR_HOVER + P.HTE_THR_RANGE);
      this.s = clamp((1 - k * H) * this.s, 1e-10, 1); left = miss();
    } else if (Math.abs(this.sg) > 0.2) this.s += 1e3 * Q;
    const a = dt / (1 + dt), b = dt / (2 + dt); this.res += a * (left - this.res); this.sg += a * (clamp(sign(e) * ratio, -1, 1) - this.sg);
    this.R = clamp((1 - b) * this.R + b * ((left - this.res) ** 2 + H * H * this.s), 1, 400);
    this.good = this.s < 0.001 ? this.good + dt : 0; this.valid = this.good > 2;
  }
}

// ---------- PX4's battery percentage ----------
K.BatteryGauge = class {
  constructor(P) { this.P = P; this.soc = null; this.used = 0; this.cell = null; this.R = 0.005; }
  // PX4's own estimate of the battery's resistance (recursive least squares), used when BAT1_R_INTERNAL is -1.
  learn(V, I) {
    if (!this.est) { this.est = [V, 0.015]; this.cov = [4.5, 0, 0, 0.3]; this.size = Math.hypot(4.5, 0.3); }
    const [a, b, c, d] = this.cov, e = this.est, k = 0.95, p0 = a - I * b, p1 = c - I * d, div = k + p0 - I * p1, g0 = p0 / div, g1 = p1 / div, miss = V - (e[0] - I * e[1]);
    const q0 = a - I * c, q1 = b - I * d, n = [(a - g0 * q0) / k, (b - g0 * q1) / k, (c - g1 * q0) / k, (d - g1 * q1) / k], size = Math.sqrt(n[0] ** 2 + 2 * n[2] ** 2 + n[3] ** 2);
    if (size < this.size) { this.est = [e[0] + g0 * miss, e[1] + g1 * miss]; this.cov = n; this.size = size; this.R = Math.max(this.est[1] / 3, 0); } else e[0] = V + e[1] * I;
  }
  step(dt, volts, amps) {                // volts and amps as the sensor reports them
    const P = this.P, used = amps * dt / 3.6, cap = P.BAT_CAPACITY > 0 ? P.BAT_CAPACITY : 0; this.used += used;
    if (P.BAT_R_INTERNAL < 0) this.learn(volts, amps); const c = volts / 3 + (P.BAT_R_INTERNAL < 0 ? this.R : P.BAT_R_INTERNAL) * amps;
    this.cell = this.cell === null ? c : this.cell + (c - this.cell) * dt / (dt + 1);      // smoothed over 1 s
    const byVolt = lerp(this.cell, P.BAT_V_EMPTY, P.BAT_V_CHARGED, 0, 1);
    if (this.soc === null) this.soc = byVolt;
    if (!cap) return this.soc = byVolt;      // no capacity set: PX4 goes by voltage alone
    const w = 0.03 * (1 - byVolt);
    this.soc = Math.max(0, (1 - w) * this.soc + w * byVolt - used / cap); this.soc = Math.min(this.soc, Math.max(0, 1 - this.used / cap));
    return this.soc;
  }
};

// ---------- the controller ----------
K.Px4 = class {
  constructor(P, o = {}) {
    this.P = P; this.rng = o.rng || new K.Rng(7); this.RATE = 800;
    this.armed = false; this.mode = 'POSITION'; this.sticks = { roll: 0, pitch: 0, yaw: 0, throttle: 0 };
    this.offboard = null; this.offboardAge = 99;     // last command from the Pi and how old it is
    this.gyro = [0, 1, 2].map(() => new LowPass2(800, P.IMU_GYRO_CUTOFF)); this.dg = [0, 1, 2].map(() => new Smooth());
    this.gyroNoise = o.gyroNoise === undefined ? 0.10 : o.gyroNoise;   // rad/s per sample: prop vibration
    this.rate = [0, 0, 0]; this.intg = [0, 0, 0]; this.sat = [0, 0, 0]; this.yawTq = new Smooth();
    this.rateSp = [0, 0, 0]; this.qSp = [1, 0, 0, 0]; this.thr = 0; this.yawFf = 0;
    this.velInt = [0, 0, 0]; this.hover = P.MPC_THR_HOVER; this.guess = new HoverGuess(P); this.minThr = 0; this.midThr = P.MPC_THR_HOVER; this.accZ = 0;
    this.dv = [0, 0].map(() => new Smooth()); this.lastV = [0, 0]; this.tilt = P.MPC_TILTMAX_LND * RAD;
    this.take = 'disarmed'; this.ramp = 0; this.armTime = 0;
    this.landed = this.contact = this.maybe = true; this.tc = this.tm = this.tl = 9;
    this.gauge = new K.BatteryGauge(P); this.warn = 0; this.lowTimer = null; this.log = [];
    this.wander = o.wander === undefined ? 1 : o.wander; this.off = [0, 0, 0]; this.voff = [0, 0, 0];
    this.n = 0; this.t = 0; this.u = [0, 0, 0, 0]; this.home = 0; this.sp = {}; this.velSpOut = [0, 0, 0];
    this.resetTask();
  }
  say(text) { this.log.push([this.t, text]); if (this.onSay) this.onSay(text); }

  arm() {
    if (this.armed) return; if (this.gauge.soc !== null && this.gauge.soc < this.P.BAT_CRIT_THR) { this.say('Arming refused: battery too low'); return; }   // COM_ARM_BAT_MIN is -1 on the drone
    this.armed = true; this.armTime = this.t; this.intg = [0, 0, 0]; this.velInt = [0, 0, 0]; this.landed = this.maybe = this.contact = true; this.home = this.est ? this.est.p[2] : 0; this.resetTask(); this.say('Armed'); }
  disarm(why) { if (!this.armed) return; this.armed = false; this.landed = true; this.lowTimer = null; this.say(why || 'Disarmed'); }
  setMode(m) {
    if (m === this.mode) return;
    if (m === 'OFFBOARD' && !(this.offboard && this.offboardAge < this.P.COM_OF_LOSS_T)) { this.say('Offboard refused: nothing from the Pi'); return; }
    this.mode = m; this.resetTask(); this.say({ OFFBOARD: 'The Pi has control', POSITION: 'You have control: Position mode', HOLD: 'Holding this spot', LAND: 'Landing' }[m] || 'Mode ' + m);
  }
  resetTask() {
    const e = this.est || { p: [0, 0, 0], v: [0, 0, 0], yaw: 0 };
    this.xy = { v: [this.mode === 'POSITION' ? e.v[0] : 0, e.v[1]], ax: [0, 0], prev: [0, 0], pos: null, brake: new Smooth(1) };
    this.z = new VelSmooth(); this.z.reset(0, clamp(e.v[2], -3, 3), e.p[2]); this.zLock = null;
    this.yawSp = null; this.yawRate = new Smooth(); this.hold = [...e.p]; this.holdYaw = e.yaw;
  }

  // ---- sticks -> setpoints (50 Hz) ----
  flightTask(dt) {
    const P = this.P, s = this.sticks, e = this.est, sp = { p: [NaN, NaN, NaN], v: [NaN, NaN, NaN], a: [NaN, NaN, NaN], yaw: NaN, yr: 0, up: false };
    const manual = this.mode === 'POSITION' || this.mode === 'ALTITUDE';
    if (manual) {
      // yaw
      this.yawRate.tau(expo(dead(s.yaw, P.MPC_HOLD_DZ), P.MPC_YAW_EXPO) * P.MPC_MAN_Y_MAX * RAD, dt, P.MPC_MAN_Y_TAU);
      if (Math.abs(this.yawRate.v) < 1e-4) this.yawRate.v = 0;
      if (this.yawRate.v !== 0) this.yawSp = null; else if (this.yawSp === null) this.yawSp = e.yaw;
      sp.yr = this.yawRate.v; sp.yaw = this.yawSp === null ? NaN : this.yawSp;
      const h = this.yawSp === null ? e.yaw : this.yawSp, c = Math.cos(h), sn = Math.sin(h);
      let f = s.pitch, r = s.roll;
      if (this.mode === 'POSITION') {
        // forward/right stick -> acceleration with drag -> speed; stick centred -> brake, then hold the spot
        f = expo(dead(f, P.MPC_HOLD_DZ), P.MPC_XY_MAN_EXPO); r = expo(dead(r, P.MPC_HOLD_DZ), P.MPC_XY_MAN_EXPO);
        const L = Math.hypot(f, r); if (L > 1) { f /= L; r /= L; }
        const x = this.xy, as = 2 * P.MPC_ACC_HOR, st = [c * f - sn * r, sn * f + c * r], a = [st[0] * as, st[1] * as], idle = L < 1e-6;
        const coef = as / P.MPC_VEL_MANUAL * x.brake.tau(idle ? Math.max(2, Math.sqrt(P.MPC_VEL_MANUAL)) : 1, dt, 0.8);
        const vn = Math.hypot(x.v[0], x.v[1]), bs = lerp(x.brake.v, 1, 2, 0, 1), boost = vn > 1e-6 ? (vn < 1 ? Math.sqrt(vn) : vn) / vn : 0;
        const dr = [0, 1].map(i => coef * (bs * boost + 1 - bs) * x.v[i]);
        if ((idle || sign(x.prev[0]) !== sign(a[0]) || sign(x.prev[1]) !== sign(a[1])) && vn < Math.hypot(dr[0], dr[1]) * dt) { dr[0] = dr[1] = 0; x.v = [0, 0]; }
        a[0] -= dr[0]; a[1] -= dr[1];
        const da = [a[0] - x.ax[0], a[1] - x.ax[1]], dn = Math.hypot(da[0], da[1]);
        for (let i = 0; i < 2; i++) { const lim = dn > 0 ? Math.abs(da[i]) / dn * P.MPC_JERK_MAX * dt : 0; x.ax[i] += clamp(da[i], -lim, lim); }
        const amax = Math.tan(this.tilt) * G, an = Math.hypot(x.ax[0], x.ax[1]), k = an > amax ? amax / an : 1, out = [x.ax[0] * k, x.ax[1] * k];
        x.v[0] += out[0] * dt; x.v[1] += out[1] * dt; x.prev = out;
        const moving = x.v[0] * x.v[0] + x.v[1] * x.v[1] > EPS;
        if (!moving && !x.pos) x.pos = [e.p[0], e.p[1]];
        if (moving && x.pos) { x.pos = null; x.v = [this.velSpOut[0], this.velSpOut[1]]; }
        if (x.pos) { sp.p[0] = x.pos[0]; sp.p[1] = x.pos[1]; }
        sp.v[0] = x.v[0]; sp.v[1] = x.v[1]; sp.a[0] = out[0]; sp.a[1] = out[1];
      } else {
        const L = Math.hypot(f, r); if (L > 1) { f /= L; r /= L; }
        const k = Math.tan(P.MPC_MAN_TILT_MAX * RAD) * G; sp.a[0] = (c * f - sn * r) * k; sp.a[1] = (sn * f + c * r) * k;
      }
      // height
      const th = expo(dead(s.throttle, P.MPC_HOLD_DZ), P.MPC_Z_MAN_EXPO), above = -(e.p[2] - this.home);
      let vz = -th * (s.throttle < 0 ? P.MPC_Z_VEL_MAX_DN : P.MPC_Z_VEL_MAX_UP);
      vz = clamp(vz, -lerp(above, 5, 10, P.MPC_TKO_SPEED, P.MPC_Z_VEL_MAX_UP), lerp(above, 5, 10, P.MPC_LAND_SPEED, P.MPC_Z_VEL_MAX_DN));
      const z = this.z; z.maxJ = P.MPC_JERK_MAX; z.step(dt);
      z.maxA = vz < 0 ? P.MPC_ACC_UP_MAX : P.MPC_ACC_DOWN_MAX; z.maxV = vz < 0 ? P.MPC_Z_VEL_MAX_UP : P.MPC_Z_VEL_MAX_DN;
      if (Math.abs(z.v) < 0.1 && Math.abs(z.a) < 0.2 && Math.abs(vz) <= EPS) { if (this.zLock === null) this.zLock = z.x; this.zLock = z.x; }
      else { if (this.zLock !== null) { z.v = this.velSpOut[2]; this.zLock = null; } z.x = e.p[2]; }
      z.target(vz);
      sp.v[2] = z.v; sp.a[2] = z.a; sp.p[2] = this.zLock === null ? NaN : this.zLock;
      sp.up = s.throttle > 0.3;
    } else if (this.mode === 'OFFBOARD') {
      const o = this.offboard || { type: 'vel', v: [0, 0, 0], yr: 0 };
      if (o.type === 'log') { sp.p = [...o.p]; sp.v = [...o.v]; sp.up = o.p[2] < e.p[2] || o.v[2] < 0; }
      else if (o.type === 'hold') { sp.p = [...o.p]; sp.up = o.p[2] < e.p[2]; }
      else { const c = Math.cos(e.yaw), sn = Math.sin(e.yaw); sp.v = [c * o.v[0] - sn * o.v[1], sn * o.v[0] + c * o.v[1], o.v[2]]; sp.up = o.v[2] < 0; }
      sp.yr = o.yr; if (ok(o.yaw)) sp.yaw = o.yaw;
    } else {                              // HOLD and LAND: stay over the spot
      sp.p = [this.hold[0], this.hold[1], this.mode === 'HOLD' ? this.hold[2] : NaN]; sp.yaw = this.holdYaw;
      if (this.mode === 'LAND') { sp.v[2] = P.MPC_LAND_SPEED; } sp.up = true;
    }
    this.sp = sp;
  }

  // ---- position and speed -> tilt and throttle (100 Hz) ----
  position(dt) {
    const P = this.P, e = this.est;
    if (!this.armed) this.take = 'disarmed';
    else {
      if (this.take === 'disarmed') this.take = 'spool';
      if (this.take === 'spool' && this.t - this.armTime > P.COM_SPOOLUP_TIME) this.take = 'ready';
      if (this.take === 'ready' && this.sp.up) { this.take = 'ramp'; this.ramp = 0; }
      if (this.take === 'ramp' && this.ramp >= 1) this.take = 'flight';
      if (this.take === 'flight' && this.landed) this.take = 'ready';
    }
    const flying = this.take === 'flight', idle = this.take !== 'ramp' && !flying;
    if (!flying) this.hover = P.MPC_THR_HOVER;
    let up = P.MPC_Z_VEL_MAX_UP; const v0 = -G / P.MPC_Z_VEL_P_ACC;
    if (idle) up = v0; else if (!flying) { this.ramp += dt / P.MPC_TKO_RAMP_T; if (this.ramp < 1) up = v0 + this.ramp * (up - v0); }
    const want = (flying ? P.MPC_TILTMAX_AIR : P.MPC_TILTMAX_LND) * RAD; this.tilt += clamp(want - this.tilt, -0.2 * dt, 0.2 * dt);
    const tmin = flying ? P.MPC_THR_MIN : 0.001;
    // state, with the filtered acceleration for the D term
    const acc = [0, 1].map(i => { const a = this.dv[i].hz((e.v[i] - this.lastV[i]) / dt, dt, P.MPC_VELD_LP); this.lastV[i] = e.v[i]; return a; });
    if (idle || (flying && this.contact)) { this.velInt = [0, 0, 0]; this.velSpOut = [0, 0, 0]; this.thr = 0.001; this.qSp = K.fromEuler(0, 0, e.yaw); this.yawFf = 0; return; }
    const sp = this.sp, ps = sp.p, vs = [...sp.v], as = [...sp.a]; if (this.take === 'ramp' && ok(vs[2])) as[2] = NaN;
    if (!ok(vs[0]) && !ok(ps[0])) this.velInt[0] = this.velInt[1] = 0;
    // position -> speed
    const kp = [P.MPC_XY_P, P.MPC_XY_P, P.MPC_Z_P], vp = [0, 0, 0];
    for (let i = 0; i < 3; i++) if (ok(ps[i])) { vp[i] = (ps[i] - e.p[i]) * kp[i]; vs[i] = ok(vs[i]) ? vs[i] + vp[i] : vp[i]; }
    if (ok(vs[0])) { const L = Math.hypot(vs[0], vs[1]); if (L > P.MPC_XY_VEL_MAX) { vs[0] *= P.MPC_XY_VEL_MAX / L; vs[1] *= P.MPC_XY_VEL_MAX / L; } }
    vs[2] = clamp(vs[2], -up, P.MPC_Z_VEL_MAX_DN); this.velSpOut = vs.map(x => ok(x) ? x : 0);
    // speed -> acceleration
    this.velInt[2] = clamp(this.velInt[2], -G, G);
    const Kp = [P.MPC_XY_VEL_P_ACC, P.MPC_XY_VEL_P_ACC, P.MPC_Z_VEL_P_ACC], Ki = [P.MPC_XY_VEL_I_ACC, P.MPC_XY_VEL_I_ACC, P.MPC_Z_VEL_I_ACC], err = [0, 0, 0];
    for (let i = 0; i < 3; i++) if (ok(vs[i])) {
      err[i] = vs[i] - e.v[i]; const a = err[i] * Kp[i] + this.velInt[i] - (i < 2 ? acc[i] * P.MPC_XY_VEL_D_ACC : 0); as[i] = ok(as[i]) ? as[i] + a : a;
    }
    this.accZ = as[2];
    // acceleration -> thrust direction and size
    let bz = [-as[0], -as[1], G]; let n = Math.hypot(...bz); bz = bz.map(x => x / n);
    const side = Math.hypot(bz[0], bz[1]); let ang = Math.atan2(side, bz[2]);
    if (ang > this.tilt && side > 0) { const k = Math.sin(this.tilt) / side; bz = [bz[0] * k, bz[1] * k, Math.cos(this.tilt)]; }
    const col = Math.min((as[2] * this.hover / G - this.hover) / bz[2], -tmin), th = bz.map(x => x * col);
    if ((th[2] >= -tmin && err[2] >= 0) || (th[2] <= -P.MPC_THR_MAX && err[2] <= 0)) err[2] = 0;
    const txy = Math.hypot(th[0], th[1]), zmax = Math.sqrt(Math.max(0, 1 - Math.min(txy, P.MPC_THR_XY_MARG) ** 2));
    th[2] = Math.max(th[2], -zmax); const xymax = Math.sqrt(Math.max(0, 1 - th[2] * th[2]));
    if (txy > xymax) { th[0] *= xymax / txy; th[1] *= xymax / txy; }
    const made = [th[0] * G / this.hover, th[1] * G / this.hover];
    if (as[0] * as[0] + as[1] * as[1] > made[0] * made[0] + made[1] * made[1]) for (let i = 0; i < 2; i++) err[i] -= 2 / Kp[0] * (as[i] - made[i]);
    for (let i = 0; i < 3; i++) if (ok(err[i])) this.velInt[i] += err[i] * Ki[i] * dt;
    // thrust direction + heading -> attitude
    const yaw = ok(sp.yaw) ? sp.yaw : e.yaw; n = Math.hypot(...th); const z = th.map(x => -x / n), yc = [-Math.sin(yaw), Math.cos(yaw), 0];
    let bx = [yc[1] * z[2], -yc[0] * z[2], yc[0] * z[1] - yc[1] * z[0]]; const bn = Math.hypot(...bx); bx = bx.map(x => x / bn);
    const by = [z[1] * bx[2] - z[2] * bx[1], z[2] * bx[0] - z[0] * bx[2], z[0] * bx[1] - z[1] * bx[0]];
    this.qSp = fromMatrix(bx, by, z); this.thr = n; this.yawFf = sp.yr;
  }

  learnHover() {
    const e = this.est, g = this.guess, T = this.thr * qrot(e.q, [0, 0, 1])[2]; g.step(0.01, -e.a[2], T, e.v, this.home - e.p[2], this.landed);
    if (!g.valid) return;
    const h = this.hover; this.hover = g.h;               // keep the throttle steady across the change
    if (this.take === 'flight' && this.mode !== 'STAB') this.velInt[2] += (this.accZ - G) * h / g.h + G - this.accZ;
  }

  // ---- hand-flown tilt (Stabilized) ----
  stabilized(dt) {
    const P = this.P, s = this.sticks, e = this.est, m = P.MPC_MAN_TILT_MAX * RAD;
    this.yawRate.tau(expo(dead(s.yaw, P.MPC_HOLD_DZ), P.MPC_YAW_EXPO) * P.MPC_MAN_Y_MAX * RAD, dt, P.MPC_MAN_Y_TAU);
    if (Math.abs(this.yawRate.v) < 1e-4) this.yawRate.v = 0;
    if (this.yawRate.v !== 0 || s.throttle < -0.9) this.yawSp = null; else if (this.yawSp === null) this.yawSp = e.yaw;
    let r = s.roll * m, p = -s.pitch * m; const L = Math.hypot(r, p); if (L > m) { r *= m / L; p *= m / L; }
    const a = Math.hypot(r, p), k = a > 1e-9 ? Math.sin(a / 2) / a : 0.5, y = (this.yawSp === null ? e.yaw : this.yawSp) / 2;
    this.qSp = qmul([Math.cos(y), 0, 0, Math.sin(y)], [Math.cos(a / 2), r * k, p * k, 0]); this.yawFf = this.yawRate.v;
    this.minThr += clamp((this.landed ? 0 : P.MPC_MANTHR_MIN) - this.minThr, -0.05 * dt, 0.05 * dt);
    this.midThr = this.guess.valid ? this.midThr + clamp(this.hover - this.midThr, -0.05 * dt, 0.05 * dt) : P.MPC_THR_HOVER;
    this.thr = s.throttle < 0 ? this.minThr + (s.throttle + 1) * (this.midThr - this.minThr) : this.midThr + s.throttle * (1 - this.midThr);
  }

  // ---- attitude -> rotation speed (200 Hz) ----
  attitude() {
    const P = this.P, q = this.est.q; let qd = this.qSp;
    const a = qrot(q, [0, 0, 1]), b = qrot(qd, [0, 0, 1]), dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let red = qnorm([dot + 1, a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]);
    red = Math.abs(red[1]) > 1 - 1e-5 || Math.abs(red[2]) > 1 - 1e-5 ? qd : qmul(red, q);
    let dy = qmul(qinv(red), qd); if (dy[0] < 0) dy = dy.map(x => -x); const w = P.MC_YAW_WEIGHT;
    qd = qmul(red, [Math.cos(w * Math.acos(clamp(dy[0], -1, 1))), 0, 0, Math.sin(w * Math.asin(clamp(dy[3], -1, 1)))]);
    let e = qmul(qinv(q), qd); if (e[0] < 0) e = e.map(x => -x);
    const up = K.qrotInv(q, [0, 0, 1]), kp = [P.MC_ROLL_P, P.MC_PITCH_P, P.MC_YAW_P / w], lim = [P.MC_ROLLRATE_MAX, P.MC_PITCHRATE_MAX, P.MC_YAWRATE_MAX];
    for (let i = 0; i < 3; i++) this.rateSp[i] = clamp(2 * e[i + 1] * kp[i] + up[i] * this.yawFf, -lim[i] * RAD, lim[i] * RAD);
  }

  // ---- rotation speed -> motors (800 Hz) ----
  rates(dt, w) {
    const P = this.P, kp = [P.MC_ROLLRATE_P, P.MC_PITCHRATE_P, P.MC_YAWRATE_P], ki = [P.MC_ROLLRATE_I, P.MC_PITCHRATE_I, P.MC_YAWRATE_I], kd = [P.MC_ROLLRATE_D, P.MC_PITCHRATE_D, P.MC_YAWRATE_D], tq = [0, 0, 0];
    const shake = this.armed && !this.landed ? this.gyroNoise : 0;
    for (let i = 0; i < 3; i++) {
      const g = this.gyro[i].step(w[i] + (shake ? shake * (i < 2 ? 1 : 0.35) * this.rng.gauss() : 0)), acc = this.dg[i].hz((g - this.rate[i]) / dt, dt, P.IMU_DGYRO_CUTOFF);
      this.rate[i] = g; let e = this.rateSp[i] - g; tq[i] = kp[i] * e + this.intg[i] - kd[i] * acc;
      if (!this.landed) {
        if (this.sat[i] > 0) e = Math.min(e, 0); if (this.sat[i] < 0) e = Math.max(e, 0);
        const f = Math.max(0, 1 - (e / (400 * RAD)) ** 2); this.intg[i] = clamp(this.intg[i] + f * ki[i] * e * dt, -P.MC_INT_LIM, P.MC_INT_LIM);
      }
    }
    tq[2] = this.yawTq.hz(tq[2], dt, P.MC_YAW_TQ_CUTOFF); this.torque = tq;
    const u = this.u = K.mix(this.thr, clamp(tq[0], -1, 1), clamp(tq[1], -1, 1), clamp(tq[2], -1, 1));
    const got = [(-u[0] + u[1] + u[2] - u[3]) * S / 2, (u[0] - u[1] + u[2] - u[3]) * S / 2, (u[0] + u[1] - u[2] - u[3]) / 4];
    for (let i = 0; i < 3; i++) { const d = tq[i] - got[i]; this.sat[i] = Math.abs(d) > 1e-4 ? sign(d) : 0; }
    return u;
  }

  landDetect(dt) {
    const P = this.P, e = this.est, man = this.mode === 'STAB', span = this.hover - P.MPC_THR_MIN;
    if (!this.armed) { this.tc = this.tm = this.tl = 9; this.contact = this.maybe = this.landed = true; return; }
    const still = Math.abs(e.v[2]) < (this.landed ? 0.625 : 0.25) && Math.hypot(e.v[0], e.v[1]) < 1.5, w = () => Math.hypot(this.rate[0], this.rate[1]);
    const down = man || this.landed || this.maybe || (ok(this.sp.v && this.sp.v[2]) && this.sp.v[2] >= 0.275);
    const c = this.thr <= P.MPC_THR_MIN + span * (this.guess.valid ? 0.6 : 0.3) && still && down;
    this.tc = c ? this.tc + dt : 0; this.contact = this.tc > 0.33;
    const m = this.thr <= (man ? P.MPC_MANTHR_MIN + 0.01 : P.MPC_THR_MIN + span * 0.1) && this.contact && w() < (this.landed ? 50 : 20) * RAD;
    this.tm = m ? this.tm + dt : 0; this.maybe = this.tm > 0.33;
    this.tl = this.maybe ? this.tl + dt : 0; const l = this.tl > 0.33;
    if (l && !this.landed) { this.landedAt = this.t; this.say('Landed'); }
    if (!l) this.landedAt = 0;
    this.landed = l;
    if (l && this.landedAt && this.t - this.landedAt > P.COM_DISARM_LAND) { this.landedAt = 0; this.disarm('Landed: motors off'); }
  }

  battery(dt, volts, amps) {
    const P = this.P, s = this.gauge.step(dt, volts, amps);
    if (!this.armed) return;
    if (s < P.BAT_LOW_THR && this.warn < 1) { this.warn = 1; this.say('Battery low'); }
    if (s < P.BAT_CRIT_THR && this.warn < 2) { this.warn = 2; this.say('Battery critical'); if (P.COM_LOW_BAT_ACT === 2 && !this.landed) { this.lowTimer = P.COM_FAIL_ACT_T; this.setMode('HOLD'); } }
    if (this.lowTimer !== null) { this.lowTimer -= dt; if (this.lowTimer <= 0) { this.lowTimer = null; if (this.mode === 'HOLD') { this.setMode('LAND'); this.say('Landing: battery critical'); } } }
  }

  // One 1/800 s step. drone: the simulated drone. Returns motor commands, or null when disarmed.
  step(drone) {
    const dt = 1 / 800, k = this.n++; this.t += dt;
    if (k % 8 === 0) {                    // 100 Hz: what the flight controller believes about itself
      const h = 0.01, r = this.rng, W = this.wander;
      for (let i = 0; i < 3; i++) {
        this.off[i] += -this.off[i] * h / 25 + W * (i < 2 ? 0.13 : 0.10) * Math.sqrt(2 * h / 25) * r.gauss();
        this.voff[i] += -this.voff[i] * h / 0.4 + W * (i < 2 ? 0.035 : 0.03) * Math.sqrt(2 * h / 0.4) * r.gauss();
      }
      const e = this.est = { p: [0, 1, 2].map(i => drone.p[i] + this.off[i]), v: [0, 1, 2].map(i => drone.v[i] + this.voff[i]), a: [...drone.acc], q: drone.q, yaw: K.euler(drone.q)[2] };
      e.p[2] += drone.d.legs; this.offboardAge += h;
      const g = drone.d.battery.sensorGain; this.battery(h, drone.battery.volts, drone.battery.current * g);
      if (this.mode === 'OFFBOARD') {
        const s = this.sticks, lim = this.P.COM_RC_STICK_OV / 100;
        if (this.offboardAge > this.P.COM_OF_LOSS_T) { this.setMode('POSITION'); this.say('The Pi went quiet: you have control'); }
        else if (Math.abs(s.roll) > lim || Math.abs(s.pitch) > lim || Math.abs(s.yaw) > lim || Math.abs(s.throttle) > lim) { this.setMode('POSITION'); this.say('Sticks moved: you have control'); }
      }
      if (this.mode !== 'STAB') { if (k % 16 === 0) this.flightTask(0.02); this.position(0.01); } else { if (this.armed && this.take !== 'flight') this.take = 'flight'; this.stabilized(0.01); }
      if (this.armed) this.learnHover(); else { this.guess.reset(); this.hover = this.midThr = this.P.MPC_THR_HOVER; }
      if (k % 16 === 0) this.landDetect(0.02);
    }
    this.est.q = drone.q;
    if (!this.armed) { this.u = [0, 0, 0, 0]; for (let i = 0; i < 3; i++) this.rate[i] = this.gyro[i].step(drone.w[i]); return null; }
    if (k % 4 === 0) this.attitude();
    return this.rates(dt, drone.w);
  }
};

function fromMatrix(x, y, z) {            // body axes in world -> quaternion
  const t = x[0] + y[1] + z[2]; let q;
  if (t > 0) { const s = Math.sqrt(t + 1) * 2; q = [s / 4, (y[2] - z[1]) / s, (z[0] - x[2]) / s, (x[1] - y[0]) / s]; }
  else if (x[0] > y[1] && x[0] > z[2]) { const s = Math.sqrt(1 + x[0] - y[1] - z[2]) * 2; q = [(y[2] - z[1]) / s, s / 4, (y[0] + x[1]) / s, (z[0] + x[2]) / s]; }
  else if (y[1] > z[2]) { const s = Math.sqrt(1 + y[1] - x[0] - z[2]) * 2; q = [(z[0] - x[2]) / s, (y[0] + x[1]) / s, s / 4, (z[1] + y[2]) / s]; }
  else { const s = Math.sqrt(1 + z[2] - x[0] - y[1]) * 2; q = [(x[1] - y[0]) / s, (z[0] + x[2]) / s, (z[1] + y[2]) / s, s / 4]; }
  return qnorm(q);
}
})();
