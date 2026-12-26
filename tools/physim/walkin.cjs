// walkin.cjs: flies the pollen that TeamCode/src/test/.../control/WalkingSim prints (shooting while driving) and says how many go in.
//   java ... org.firstinspires.ftc.teamcode.control.WalkingSim 2 > new.txt; node tools/physim/walkin.cjs new.txt [more files]
// Every pollen: the launches fitted to the team's reports (shot_presets.cjs), its own place, heading, speed and the robot's speed;
// besides that +-45 rpm and +-2 deg by chance. In = through the opening's house shape.
const fs = require('fs'), path = require('path'), m = require('./shot_presets.cjs');
const IN = .0254, G = 9.81, RHO = 1.204, R = 1.4 * IN, A = Math.PI * R * R, M = .0245, D = Math.PI / 180, C30 = Math.cos(30 * D);
// LAUNCHES=file: the fit (15 s) is kept there for the next run
const kept = process.env.LAUNCHES, shots = kept && fs.existsSync(kept) ? JSON.parse(fs.readFileSync(kept)) : m.fitShots().map(({ share, angle, spin, cd, lo, hi }) => ({ share, angle, spin, cd, lo, hi }));
if (kept && !fs.existsSync(kept)) fs.writeFileSync(kept, JSON.stringify(shots));
const CX = m.CELL_X, LX = m.LIP_X;
let seed = 1; const rnd = () => (seed = seed * 16807 % 2147483647) / 2147483647, g = () => Math.sqrt(-2 * Math.log(rnd())) * Math.cos(2 * Math.PI * rnd());
function flies(s, rpm, x, y, dir, vx, vy, dt = .004) {
  const v = rpm * s.share * 2 * Math.PI / 60 * .025 / 2, cx = Math.cos(dir), cy = Math.sin(dir), surf = s.spin * v;
  const p = [(x - 2.5 * cx) * IN, (y - 2.5 * cy) * IN, 10.6 * IN], u = [v * Math.cos(s.angle * D) * cx + vx * IN, v * Math.cos(s.angle * D) * cy + vy * IN, v * Math.sin(s.angle * D)];
  let before = -1;
  for (let t = 0; t < 2; t += dt) {
    const sp = Math.hypot(...u), q = .5 * RHO * A * sp / M, sr = surf / sp, lf = sr / (2.022 * sr + .981), h = Math.hypot(u[0], u[1]);
    const a = [-q * s.cd * u[0] + q * lf * u[2] * u[0] / h, -q * s.cd * u[1] + q * lf * u[2] * u[1] / h, -G - q * s.cd * u[2] - q * lf * h];
    for (let i = 0; i < 3; i++) { u[i] += a[i] * dt; p[i] += u[i] * dt; }
    const px = p[0] / IN - LX, pz = p[2] / IN - 53.5, d = px * C30 + pz * .5;
    if (d <= 0 && before > 0) { const up = pz * C30 - px * .5, side = Math.abs(p[1] / IN); return up > -.3 && side < 9 && up < 14 - .64 * side - .5; }
    before = d;
    if (p[2] < 0) return false;
  }
  return false;
}
module.exports = { flies, shots, CX };
if (require.main !== module) return;
// EACH=1: one line per pollen with its share in; ALL=1: every drive at every stick; N = flights per launch
const fly = shots.filter((_, i) => i % (+process.env.SKIP || 1) === 0);     // SKIP=3: every third launch, quicker
const files = process.argv.slice(2), N = +(process.env.N || 1), all = {}, names = new Set(), sticks = new Set();
for (const f of files) {
  const o = all[f] = {}; seed = 1;
  const add = (k, i, v) => { const e = o[k] = o[k] || [0, 0, 0, 0, 0, 0, 0, 0]; e[i] += v; };
  for (const line of fs.readFileSync(f, 'utf8').split('\n')) {
    const c = line.trim().split('|'); if (c[0] !== 'R' && c[0] !== 'P') continue;
    names.add(c[1]); sticks.add(c[2]);
    const keys = [c[1] + '|' + c[2], c[1], '|' + c[2], 'off' + c[3], 'all'];
    if (c[0] === 'R') { for (const k of keys) { add(k, 0, 1); if (c[5] !== 'NaN') { add(k, 1, +c[5]); add(k, 2, 1); } add(k, 5, +c[6]); } continue; }
    const [x, y, h, vx, vy, dist, off] = c.slice(6, 13).map(Number); let n = 0;
    for (let i = 0; i < N; i++) for (const s of fly) n += flies(s, (s.lo + s.hi) / 2 + dist + off + 45 * g(), CX + x, y, h + 2 * D * g(), vx, vy);
    if (process.env.EACH) console.log([...c.slice(1), (n / N / fly.length).toFixed(3)].join('|'));
    for (const k of keys) { add(k, 3, n / N / fly.length); add(k, 4, 1); if (c[4] === '3') { add(k, 6, +c[5]); add(k, 7, 1); } }
  }
}
const show = (title, k) => console.log(title.padEnd(26) + files.map(f => { const e = all[f][k]; return e ? `${(e[3] / e[0]).toFixed(2)} of 4 (${(e[4] / e[0]).toFixed(1)} shot, feed ${(e[1] / Math.max(1, e[2])).toFixed(2)} s, done ${(e[6] / Math.max(1, e[7])).toFixed(2)} s, ${(e[5] / e[0]).toFixed(0)} in)` : '-'; }).map(s => s.padEnd(62)).join(''));
console.log(''.padEnd(26) + files.map(f => path.basename(f).padEnd(62)).join(''));
for (const k of ['all', 'off0', 'off50', 'off150']) show(k === 'all' ? 'all' : 'starts ' + k.slice(3) + ' deg off', k);
for (const s of sticks) show('stick ' + s, '|' + s);
for (const n of names) show(n, n);
if (process.env.ALL) for (const n of names) for (const s of sticks) show(n + ' ' + s, n + '|' + s);
