// When does the drone warn and land by itself, and how much is really left then?   node battery_test.js
for (const f of ['drone', 'physics', 'px4', 'sim']) require('./' + f + '.js');
const K = globalThis.Kestrel, pct = x => (100 * x).toFixed(0).padStart(3) + '%';
console.log('A pilot who ignores every warning and keeps hovering:\n');
console.log('setting   | battery at take-off | warns: shown, really left | lands: shown, really left, after | result');
const SETS = [['before', K.px4OldBattery], ['now', {}]];   // before = until 2026-12-22
for (const [name, set] of SETS) for (const charge of [1, 0.8, 0.6, 0.5, 0.4, 0.3]) {
  const s = new K.Sim({ settings: Object.assign({}, K.px4, set), charge, wind: 2, seed: 4 }), fc = s.fc, b = s.drone.battery; let warn = null, land = null, armed = 0;
  fc.onSay = t => { if (t === 'Battery low') warn = [fc.gauge.soc, b.soc, armed && s.t - armed]; if (t.startsWith('Landing: battery')) land = [fc.gauge.soc, b.soc, s.t - armed]; };
  s.pilot = () => { if (s.n === 1600) { fc.arm(); if (fc.armed) armed = s.t; } fc.sticks.throttle = s.t > 3 && s.drone.height() < 1.8 && fc.mode === 'POSITION' ? 0.8 : 0; };
  while (s.t < 900 && !s.drone.crashed && !(s.t > 20 && !fc.armed)) s.run(0.5);
  const show = x => x ? `${pct(x[0])}  ${pct(x[1])}  ${x[2] < 3 ? 'on the ground' : x[2].toFixed(0) + ' s'}` : ' -';
  console.log(`${name.padEnd(9)} | ${pct(charge).padEnd(19)} | ${show(warn).padEnd(25)} | ${show(land).padEnd(32)} | ${!armed ? 'refuses to arm' : s.drone.crashed ? 'fell, battery empty' : 'landed safely'}`);
}

// The same question for real flights: both settings, fed with the voltage and current those flights logged.
console.log('\nreal log | setting   | shown at take-off | would warn at | would land at  | shown at the end | what really happened');
// What was really left is counted back from log 100, where the battery ran empty.
for (const [n, note] of [[96, 'landed, 36% really left'], [98, 'landed, 16% really left'], [100, 'ran empty at 73.5 s']]) {
  require('./flights/' + n + '.js'); const f = globalThis.KestrelFlights[n];
  for (const [name, set] of SETS) {
    const g = new K.BatteryGauge(Object.assign({}, K.px4, set)); let warn = '-', land = '-', first = 0; const end = Math.min(f.seconds, n === 100 ? 73 : f.air[1]);
    for (let t = -5; t < end; t += 0.01) { const L = K.logged(f, Math.max(0, t)), s = g.step(0.01, t < 0 ? f.rest : L.volts, t < 0 ? 0.8 : L.amps); if (t < 0) first = s; if (s < 0.4 && warn === '-') warn = Math.max(0, t).toFixed(0) + ' s'; if (s < 0.3 && land === '-') land = (Math.max(0, t) + 5).toFixed(0) + ' s'; }
    if (first < K.px4.BAT_CRIT_THR) { warn = '-'; land = 'refuses to arm'; }
    console.log(`${n}`.padEnd(8), '|', name.padEnd(9), '|', pct(first).padEnd(17), '|', warn.padEnd(13), '|', land.padEnd(14), '|', pct(g.soc).padEnd(16), '|', note);
  }
}
