// pretrain_walk.cjs: what a shot while driving needs on top of the calculation (DrivingShot), learned from simulated bursts BEFORE the robot
// has any report: the table DrivingSpeed.PRETRAINED. And it scores such bursts: pollen in, all 4 in, time, way.
//   sh: java ... WalkingSim 2 -Dchance=60 -Dseed=1 ... > a.txt        (drives by chance, see WalkingSim.chance)
//   node tools/physim/pretrain_walk.cjs fit a.txt                      prints the Java rows
//   node tools/physim/pretrain_walk.cjs score a.txt b.txt ...          one line per file
//   node tools/physim/pretrain_walk.cjs unsure driving.txt standing.txt [out]   every launch that fits the reports by itself: how far off is the
//       calculation while driving, once the standing shots are learned? = what the learner should expect (DrivingSpeed.UNSURE_*, REACH_IN)
// Flights: walkin.cjs (launches fitted to the team's reports). SIGMA = how much one pollen's landing scatters (rpm): 98 = the worst case of
// the team's reports of 25 Dec 2026. Never fit and score with the same seeds.
const fs = require('fs'), os = require('os'), path = require('path'), { fork } = require('child_process'), CHILD = process.argv[2] === 'child';
process.env.LAUNCHES = process.env.LAUNCHES || path.join(os.tmpdir(), '33541_launches.json');
const W = require('./walkin.cjs'), D = Math.PI / 180, SIGMA = +(process.env.SIGMA || 98), SKIP = +(process.env.SKIP || 3);
const E = []; for (let e = -720; e <= 960; e += 40) E.push(e);
const FLY = W.shots.filter((_, i) => i % SKIP === 0), NODE_R0 = 26, NODE_STEP = 10, NODES = 5, FROM = 2, MAX_IPS = 16;

/** Per launch: the chance to go in for every speed added, E, and the chance to land too low. */
function curves(p) {
  return FLY.map(s => {
    const h = E.map(e => { let n = 0; for (const o of [-2, 0, 2]) n += W.flies(s, (s.lo + s.hi) / 2 + p.dist + p.off + e, W.CX + p.x, p.y, p.h + o * D, p.vx, p.vy, .006); return n / 3; });
    const smooth = h => E.map((_, i) => { let a = 0, w = 0; h.forEach((q, j) => { const g = Math.exp(-.5 * ((i - j) * 40 / SIGMA) ** 2); a += q * g; w += g; }); return a / w; });
    const sum = h.reduce((a, q) => a + q, 0), middle = sum ? h.reduce((a, q, i) => a + q * E[i], 0) / sum : 1e9;
    return [smooth(h), smooth(h.map((q, i) => E[i] < middle ? 1 - q : 0))];
  });
}
if (CHILD) { process.on('message', q => process.send(q.map(p => curves(p)), () => process.exit())); return; }

function read(f) {
  const bursts = [];
  for (const line of fs.readFileSync(f, 'utf8').split('\n')) {
    const c = line.trim().split('|');
    if (c[0] === 'R') bursts.push({ name: c[1], feed: +c[5], way: +c[6], volts: +c[7], p: [] });
    if (c[0] !== 'P') continue;
    const [x, y, h, vx, vy, dist, off, turn] = c.slice(6, 14).map(Number), r = Math.hypot(x, y), v = Math.hypot(vx, vy), all = Math.max(0, Math.min(1, v / FROM - 1));
    const to = -all * (vx * x + vy * y) / r, left = all * (-vy * x + vx * y) / r;
    bursts[bursts.length - 1].p.push({ t: +c[5], x, y, h, vx, vy, dist, off, turn, r, v, drives: Math.min(1, Math.hypot(to, left) / (2 * FROM)), along: Math.max(-2, Math.min(2, to / MAX_IPS)) });
  }
  return bursts;
}
async function fly(bursts) {
  const all = bursts.flatMap(b => b.p), n = Math.max(1, Math.min(10, os.cpus().length - 2)), size = Math.ceil(all.length / n);
  const parts = await Promise.all(Array.from({ length: n }, (_, i) => all.slice(i * size, (i + 1) * size)).filter(q => q.length).map(q => new Promise((ok, no) => {
    const w = fork(__filename, ['child'], { serialization: 'advanced' }); w.on('message', ok); w.on('error', no); w.send(q); })));
  parts.flat().forEach((h, i) => { all[i].in = h.map(q => q[0]); all[i].low = h.map(q => q[1]); });
}
const at = (h, e) => { const i = Math.max(0, Math.min(E.length - 1.001, (e - E[0]) / 40)), k = Math.floor(i); return h[k] + (i - k) * (h[k + 1] - h[k]); };
/** The table's rpm for a pollen, and which nodes it uses. */
function nodes(p) { const r = Math.max(0, Math.min(NODES - 1, (p.r - NODE_R0) / NODE_STEP)), i = Math.min(Math.floor(r), NODES - 2); return [i, r - i]; }
function rpm(T, p) { const [i, u] = nodes(p); return p.drives * ((1 - u) * T[i][0] + u * T[i + 1][0]) + p.along * ((1 - u) * T[i][1] + u * T[i + 1][1]); }
/** {pollen in (of 4), all 4 in}, with the table T on top. */
function score(bursts, T) {
  let one = 0, four = 0;
  for (const b of bursts) for (let l = 0; l < FLY.length; l++) {
    let all = b.p.length === 4 ? 1 : 0;
    for (const p of b.p) { const q = at(p.in[l], T ? rpm(T, p) : 0); one += q; all *= q; }
    four += all;
  }
  return [one / bursts.length / FLY.length, four / bursts.length / FLY.length];
}
const median = (a, q = .5) => a.sort((x, y) => x - y)[Math.floor(q * (a.length - 1))];
(async () => {
  const [what, ...files] = process.argv.slice(2);
  if (what === 'score') for (const f of files) {
    const b = read(f); await fly(b);
    const [one, four] = score(b), done = b.filter(q => q.p.length === 4), t = done.map(q => q.p[3].t), v = done.flatMap(q => q.p.map(p => p.v));
    const best = b.map(q => q.p.length < 4 ? 0 : 1).reduce((x, y) => x + y, 0);
    console.log(`${path.basename(f).padEnd(22)} all 4 in ${(100 * four).toFixed(1)} %, ${one.toFixed(2)} of 4 | supply starts ${median(b.map(q => q.feed).filter(x => x === x)).toFixed(2)} s, 4th out ${median([...t]).toFixed(2)} s, mean ${(t.reduce((x, y) => x + y, 0) / t.length).toFixed(2)}, 90 % ${median(t, .9).toFixed(2)} | `
      + `${median(v).toFixed(0)} in/s when they leave | off its speed: sd ${Math.sqrt(done.flatMap(q => q.p).reduce((s, p) => s + Math.min(150, Math.abs(p.off)) ** 2, 0) / done.length / 4).toFixed(0)}, slips ${(100 * done.flatMap(q => q.p).filter(p => p.off < -150).length / done.length / 4).toFixed(1)} % | not all out ${b.length - best} of ${b.length} | ${(b.reduce((s, q) => s + q.way, 0) / b.length).toFixed(0)} in in 1.5 s`);
  }
  if (what === 'unsure') {
    const drive = read(files[0]), stand = read(files[1]); await fly(drive); await fly(stand);
    const P = drive.flatMap(b => b.p).filter(p => p.drives > .9), Q = stand.flatMap(b => b.p), res = [];
    // the speeds that go in from there, without the scatter: [lowest, highest] added
    const climb = (T, value) => { let best = value(); for (const step of [80, 40, 20, 10]) for (let r = 0; r < 4; r++) { let moved = false;
      for (const row of T) for (let j = 0; j < row.length; j++) for (const d of [step, -step]) { row[j] += d; const v = value(); if (v > best + 1e-9) { best = v; moved = true; } else row[j] -= d; } if (!moved) break; } };
    const flat = (T, p) => { const [i, u] = nodes(p); return (1 - u) * T[i][0] + u * T[i + 1][0]; };
    // (p.off, how far it left off its aim, is in the curves: taken out, because the learner knows the measured speed)
    for (let l = 0; l < FLY.length; l++) {
      const S = Array.from({ length: NODES }, () => [0]), T = Array.from({ length: NODES }, () => [0, 0]);
      climb(S, () => Q.reduce((s, p) => s + at(p.in[l], flat(S, p) - p.off), 0) / Q.length - S.reduce((s, r) => s + (r[0] / 400) ** 2, 0) / 2000);
      climb(T, () => P.reduce((s, p) => s + at(p.in[l], flat(S, p) + rpm(T, p) - p.off), 0) / P.length - T.reduce((s, r) => s + (r[0] / 400) ** 2 + (r[1] / 400) ** 2, 0) / 2000);
      res.push({ S, T });
    }
    const mean = a => a.reduce((x, y) => x + y, 0) / a.length, sd = a => Math.sqrt(mean(a.map(x => (x - mean(a)) ** 2))), cor = (a, b) => { const x = mean(a), y = mean(b); return mean(a.map((q, i) => (q - x) * (b[i] - y))) / sd(a) / sd(b); };
    for (const [n, f] of [['standing', r => r.S.map(x => x[0])], ['always', r => r.T.map(x => x[0])], ['along', r => r.T.map(x => x[1])]]) {
      const c = Array.from({ length: NODES }, (_, i) => res.map(r => f(r)[i]));
      console.log(n.padEnd(9) + c.map((a, i) => `${NODE_R0 + i * NODE_STEP} in: ${mean(a).toFixed(0)} +-${sd(a).toFixed(0)}`.padStart(18)).join('') + '   like the next node: ' + [0, 1, 2, 3].map(i => cor(c[i], c[i + 1]).toFixed(2)).join(' '));
    }
    if (files[2]) fs.writeFileSync(files[2], JSON.stringify({ res, windows: drive.filter(b => b.p.length === 4).map(b => b.p.map(p => ({ r: p.r, b: Math.atan2(p.y, p.x) / D, v: [p.vx, p.vy], x: p.x, y: p.y, off: p.off, in: p.in.map(h => h.map(q => +q.toFixed(3))), low: p.low.map(h => h.map(q => +q.toFixed(3))) }))) }));
  }
  if (what === 'fit') {
    const b = files.flatMap(read); await fly(b);
    const T = Array.from({ length: NODES }, () => [0, 0]), prior = T => T.reduce((s, r) => s + (r[0] / 120) ** 2 + (r[1] / 150) ** 2, 0) / 2 / 400;
    const value = () => { const s = score(b, T); return s[1] + s[0] / 40 - prior(T); };
    const show = () => score(b, T).map((q, i) => i ? (100 * q).toFixed(1) + ' %' : q.toFixed(3) + ' of 4').join(', all 4 ');
    console.log('before', show(), 'bursts', b.length);
    let best = value();
    for (const step of [80, 40, 20, 10]) for (let round = 0; round < 4; round++) {
      let moved = false;
      for (const row of T) for (const j of [0, 1]) for (const d of [step, -step]) { row[j] += d; const v = value(); if (v > best + 1e-7) { best = v; moved = true; } else row[j] -= d; }
      if (!moved) break;
    }
    console.log('after ', show());
    console.log('{always, along} at ' + T.map((_, i) => NODE_R0 + i * NODE_STEP).join(', ') + ' in:\n{' + T.map(r => `{${r[0]}, ${r[1]}}`).join(', ') + '}');
    // the same without a model: the best speed to add, by distance and way
    for (const [n, f] of [['at the hive', p => p.along > .3], ['across', p => Math.abs(p.along) <= .3 && p.drives > .9], ['away', p => p.along < -.3], ['standing', p => p.drives < .1]])
      console.log(n.padEnd(12) + T.map((_, i) => { const q = b.flatMap(x => x.p).filter(p => f(p) && Math.abs(p.r - NODE_R0 - i * NODE_STEP) < 5); if (q.length < 25) return '-'.padStart(22);
        const m = E.map((_, k) => q.reduce((s, p) => s + p.in.reduce((a, h) => a + h[k], 0), 0) / q.length / FLY.length), top = Math.max(...m); let a = 0, w = 0; m.forEach((x, k) => { if (x > top - .02) { a += E[k]; w++; } });
        return `${(a / w).toFixed(0)} (${(100 * m[E.indexOf(0)]).toFixed(0)}->${(100 * top).toFixed(0)} %, ${q.length})`.padStart(22); }).join(''));
  }
})();
