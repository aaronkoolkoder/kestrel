// Compares the simulator with the real flights:  node check.js        (all)   or   node check.js 90 96
const fs = require('fs'), path = require('path');
for (const f of ['drone', 'physics', 'px4', 'sim']) require('./' + f + '.js');
const K = globalThis.Kestrel, dir = path.join(__dirname, 'flights'); require(path.join(dir, 'list.js'));
const want = process.argv.slice(2).filter(a => /^\d+$/.test(a)), list = globalThis.KestrelFlightList.filter(n => !want.length || want.includes(n));
const rms = a => Math.sqrt(a.reduce((s, x) => s + x * x, 0) / Math.max(1, a.length)), mean = a => a.reduce((s, x) => s + x, 0) / Math.max(1, a.length);
console.log('flight mode      | off the ground, s | height error  | motors in the air | battery under load | gauge at end | end of the simulated flight');
console.log('                 |   real  simulated |   rms, m      |   real  simulated |   real  simulated  |  real   sim  |');
for (const n of list) {
  require(path.join(dir, n + '.js')); const f = globalThis.KestrelFlights[n], s = K.refly(f), rows = [];
  while (s.t < f.seconds && !s.drone.crashed) { s.run(0.1); rows.push([s.t, s.drone.height(), mean(s.fc.u), s.drone.battery.volts, s.fc.gauge.soc]); }
  const flip = f.att[0].findIndex((r, i) => Math.abs(r) > 500 || Math.abs(f.att[1][i]) > 500) / 20, end = Math.min(f.air[1] - 1, flip > 0 ? flip - 0.5 : 1e9);
  const real = rows.map(r => K.logged(f, r[0])), up = a => { const i = a.findIndex(h => h > 0.25); return i < 0 ? NaN : rows[i][0]; };
  const air = rows.map((r, i) => i).filter(i => rows[i][0] > f.air[0] + 1 && rows[i][0] < end), g = (h) => air.map(h);
  const span = f.set.PWM_MAX - f.set.PWM_MIN, pct = u => ((f.set.PWM_MIN - 1000 + u * span) / 10).toFixed(1).padStart(5);
  const mode = [...new Set(f.modes.filter(m => m[0] < f.air[1]).map(m => m[1].slice(0, 4)))].join('+');
  console.log(`${n.padStart(5)}  ${mode.padEnd(9).slice(0, 9)} | ${up(real.map(r => -r.p[2])).toFixed(1).padStart(6)} ${up(rows.map(r => r[1])).toFixed(1).padStart(8)}   | ${rms(g(i => rows[i][1] + real[i].p[2])).toFixed(2).padStart(6)}        | ${pct(mean(g(i => mean(real[i].motors))))} ${pct(mean(g(i => rows[i][2])))} %     | ${mean(g(i => real[i].volts)).toFixed(2).padStart(6)} ${mean(g(i => rows[i][3])).toFixed(2).padStart(6)} V    | ${(100 * real[real.length - 1].left).toFixed(0).padStart(4)}% ${(100 * rows[rows.length - 1][4]).toFixed(0).padStart(4)}% | ${s.drone.crashed ? `${s.t.toFixed(1)} s: ${s.drone.crashWhy}` : 'ok'} (real: ${flip > 0 ? 'tipped over at ' + flip.toFixed(1) + ' s' : 'ok'})`);
}
