// driving_shots.cjs: the tables of DrivingShot.java. A robot that drives away from the hive (+) or at it (-) while it shoots: how much
// faster or slower than standing at the same place its flywheel must turn, and how many go in at best. Prints the Java rows.
//   node tools/physim/driving_shots.cjs          (~20 s, a process per range)
// Flights: walkin.cjs. Averaged over 0 and 30 deg beside the cell: from 0 to 55 deg the speeds are the same within 40 rpm.
const { execFile } = require('child_process'), W = require('./walkin.cjs'), D = Math.PI / 180;
const RANGES = [28, 34, 40, 46, 52, 58, 64, 70], SPEEDS = [-60, -45, -30, -15, 0, 15, 30, 45, 60];
function row(r) {
  const S = W.shots.filter((_, i) => i % 2 === 1), E = []; for (let e = -480; e <= 1200; e += 40) E.push(e);
  return SPEEDS.map(v => {
    const h = E.map(() => 0);
    for (const b of [0, 30]) {
      const x = W.CX + r * Math.cos(b * D), y = r * Math.sin(b * D), to = Math.atan2(-y, W.CX - x);
      E.forEach((e, i) => { for (const s of S) for (const o of [-2, 2]) h[i] += W.flies(s, (s.lo + s.hi) / 2 + e, x, y, to + o * D, v * Math.cos(b * D), v * Math.sin(b * D), .004) / S.length / 4; });
    }
    // the speed scatters by ~70 rpm; the middle of what is nearly as good as the best
    const sm = h.map((_, i) => { let a = 0, w = 0; h.forEach((q, j) => { const g = Math.exp(-.5 * ((i - j) * 40 / 70) ** 2); a += q * g; w += g; }); return a / w; });
    const top = Math.max(...sm); let a = 0, w = 0; sm.forEach((q, i) => { if (q > top - .03) { a += E[i]; w++; } });
    return [a / w, top];
  });
}
if (process.argv[2]) console.log(JSON.stringify(row(+process.argv[2])));
else Promise.all(RANGES.map(r => new Promise((ok, no) => execFile(process.execPath, [__filename, r], (e, out) => e ? no(e) : ok(JSON.parse(out)))))).then(T => {
  const mid = SPEEDS.indexOf(0), line = a => '            {' + a.join(', ') + '},';
  console.log('// ranges ' + RANGES + ' in; speeds ' + SPEEDS + ' in/s\nRPM\n' + T.map(t => line(t.map(q => Math.round((q[0] - t[mid][0]) / 5) * 5))).join('\n'));
  console.log('IN (%)\n' + T.map(t => line(t.map(q => Math.round(100 * q[1])))).join('\n'));
});
