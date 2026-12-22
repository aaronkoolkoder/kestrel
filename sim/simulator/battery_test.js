// When does the drone warn and land by itself, and how much is really left then?   node battery_test.js
for (const f of ['drone', 'physics', 'px4', 'sim']) require('./' + f + '.js');
const K = globalThis.Kestrel, pct = x => (100 * x).toFixed(0).padStart(3) + '%';
console.log('setting | battery at take-off | warning: shown, really left | lands: shown, really left, after | result');
for (const Ri of [0.05, 0.015]) for (const charge of [1, 0.6, 0.45, 0.3]) {
  const s = new K.Sim({ settings: Object.assign({}, K.px4, { BAT_R_INTERNAL: Ri }), charge, wind: 2, seed: 4 }); let warn = null, land = null; const fc = s.fc, b = s.drone.battery;
  fc.onSay = t => { if (t === 'Battery low') warn = [fc.gauge.soc, b.soc]; if (t.startsWith('Landing: battery')) land = [fc.gauge.soc, b.soc, s.t]; };
  s.pilot = () => { if (s.n === 1600) fc.arm(); fc.sticks.throttle = s.t > 3 && s.drone.height() < 1.8 && fc.mode === 'POSITION' && !warn ? 0.8 : 0; };
  while (s.t < 900 && !s.drone.crashed && !(s.t > 20 && !fc.armed)) s.run(0.5);
  console.log(`${String(Ri).padEnd(7)} | ${pct(charge)}                | ${warn ? `${pct(warn[0])}  ${pct(warn[1])}` : ' none     '}                 | ${land ? `${pct(land[0])}  ${pct(land[1])}  ${land[2].toFixed(0).padStart(3)} s` : ' never          '}           | ${s.drone.crashed ? 'fell after ' + s.t.toFixed(0) + ' s, battery empty' : 'landed safely'}`);
}

// The same question for real flights: today's settings, fed with the voltage and current those flights logged.
console.log('\nreal log | setting | shown at take-off | would warn at | would land at | shown at the end | what really happened');
for (const [n, note] of [[96, 'landed, battery about 40% left'], [98, 'landed, about 20% left'], [100, 'battery gave out at 73.5 s']]) {
  require('./flights/' + n + '.js'); const f = globalThis.KestrelFlights[n];
  for (const Ri of [0.05, 0.015]) {
    const g = new K.BatteryGauge(Object.assign({}, K.px4, { BAT_R_INTERNAL: Ri })); let warn = '-', land = '-', first = 0; const end = Math.min(f.seconds, n === 100 ? 73 : f.air[1]);
    for (let t = -5; t < end; t += 0.01) { const L = K.logged(f, Math.max(0, t)), s = g.step(0.01, t < 0 ? f.rest : L.volts, t < 0 ? 0.8 : L.amps); if (t < 0) first = s; if (s < 0.4 && warn === '-') warn = Math.max(0, t).toFixed(0) + ' s'; if (s < 0.3 && land === '-') land = (Math.max(0, t) + 5).toFixed(0) + ' s'; }
    console.log(`${n}`.padEnd(8), '|', String(Ri).padEnd(7), '|', pct(first).padEnd(17), '|', warn.padEnd(13), '|', land.padEnd(13), '|', pct(g.soc).padEnd(16), '|', note);
  }
}
