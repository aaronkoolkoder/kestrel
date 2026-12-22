// Ties the drone, the flight controller and the wind together, and re-flies logged flights.
(function () {
const K = globalThis.Kestrel = globalThis.Kestrel || {};
const HZ = K.HZ = 800;

K.Sim = class {
  constructor(o = {}) {
    this.o = o; const rng = this.rng = new K.Rng(o.seed || 1), P = this.P = o.settings || K.px4;
    this.drone = new K.Drone(K.drone, { rng, pwmMin: P.PWM_MIN, pwmMax: P.PWM_MAX, charge: o.charge, water: o.water, mass: o.mass, pumpCell: o.pumpCell, packShift: o.packShift, wobble: o.wobble });
    if (o.yaw) this.drone.q = K.fromEuler(0, 0, o.yaw);
    if (o.at) { this.drone.p[0] = o.at[0]; this.drone.p[1] = o.at[1]; }
    this.fc = new K.Px4(P, { rng, wander: o.wander });
    this.wind = new K.Wind(rng, o.wind || 0, o.windFrom || 0); this.air = [0, 0, 0];
    this.t = 0; this.n = 0;
  }
  step() {
    if (this.n % 16 === 0) { this.air = this.wind.step(0.02); if (this.pilot) this.pilot(this); }
    this.drone.step(1 / HZ, this.fc.step(this.drone), this.air);
    this.t = ++this.n / HZ;
  }
  run(seconds) { const end = this.n + Math.round(seconds * HZ); while (this.n < end && !this.drone.crashed) this.step(); }
};

// ---------- real flights ----------
const lin = (a, t, hz) => { const x = t * hz, i = Math.max(0, Math.min(a.length - 1, Math.floor(x))), j = Math.min(a.length - 1, i + 1); return a[i] + (a[j] - a[i]) * Math.min(1, Math.max(0, x - i)); };
// Everything the log says at time t (seconds since arming).
K.logged = (f, t) => {
  let mode = f.modes[0][1]; for (const m of f.modes) if (m[0] <= t) mode = m[1];
  return {
    mode, p: [lin(f.pos[0], t, 10) / 100, lin(f.pos[1], t, 10) / 100, -lin(f.pos[2], t, 10) / 100], att: f.att.map(a => lin(a, t, 20) / 10 * Math.PI / 180),
    motors: f.mot.map(m => lin(m, t, 10) / 1000), sticks: { roll: lin(f.stk[0], t, 10) / 1000, pitch: lin(f.stk[1], t, 10) / 1000, yaw: lin(f.stk[2], t, 10) / 1000, throttle: lin(f.stk[3], t, 10) / 1000 },
    volts: lin(f.bat[0], t, 2) / 100, amps: lin(f.bat[1], t, 2) / 10, left: lin(f.bat[2], t, 2) / 1000,
  };
};
// The simulated drone gets the same sticks, mode switches, settings, weight and battery as the real one had.
K.refly = (f, o = {}) => {
  const settings = Object.assign({}, K.px4Before, f.set, { COM_LOW_BAT_ACT: 0, COM_DISARM_LAND: 1e9 });   // the log decides when it lands and disarms
  const full = f.n === 101, weight = f.mass || (f.n < 88 ? 1.15 : 1.377);
  const s = new K.Sim(Object.assign({ settings, seed: 5, yaw: f.att[2][0] / 10 * Math.PI / 180, at: [f.pos[0][0] / 100, f.pos[1][0] / 100],
    mass: full ? weight - 0.15 : weight, water: full ? 0.15 : 0, pumpCell: false, charge: K.Battery.socFromRest(K.drone.battery, f.rest + 0.03) }, o));
  let k = 0, c = 0; const pi = f.pi || [];
  s.fc.P.COM_RC_STICK_OV = 1e9;           // the mode changes come from the log
  s.pilot = () => {
    const t = s.t, fc = s.fc; if (s.n === 0) { fc.mode = f.modes[0][1]; return; } if (!fc.armed && s.n < 32) fc.arm();
    fc.sticks = K.logged(f, t).sticks;
    const next = f.modes[k] && f.modes[k][0] <= t;
    while (c < pi.length && (pi[c][0] <= t || (next && pi[c][0] - f.modes[k][0] < 0.3))) {
      const q = pi[c++], v = (x, d) => x === null ? NaN : x / d;
      fc.offboard = { type: 'log', p: [v(q[1], 100), v(q[2], 100), v(q[3], 100)], v: [v(q[4], 100), v(q[5], 100), v(q[6], 100)], yaw: v(q[7], 1000), yr: q[8] === null ? 0 : q[8] / 1000 };
      fc.offboardAge = 0;
    }
    while (k < f.modes.length && f.modes[k][0] <= t) { const m = f.modes[k++][1]; if (['HOLD', 'RETURN', 'LAND'].includes(m) && pi.length) { fc.offboardAge = 0; fc.setMode('OFFBOARD'); } else { if (m === 'OFFBOARD') fc.offboardAge = 0; fc.setMode(m === 'RETURN' ? 'HOLD' : m); } }
  };
  return s;
};
})();
