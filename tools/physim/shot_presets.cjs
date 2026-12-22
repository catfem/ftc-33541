// Rebuilds the TeleOp shot presets (SimShotDatabase.java):   node tools/physim/shot_presets.cjs
//
// Hive:   Competition Manual figures 9-8 to 9-11. The raised cell's opening is a house-shaped window
//         tilted 30 degrees back from vertical: 20 in wide, lip 53.5 in up, peak 65.6 in up.
// Shot:   the pollen leaves the CAD's exit 10.6 in up and flies with drag and topspin.
// Fit:    launch angle, exit speed and the usual shooting distance are not measured. Hundreds of
//         combinations are weighed by how well they explain the team's 120 reported pollen; the
//         presets average over the ones that do, so a spot is good only if it is good for all of them.
// Score:  expected pollen in, out of 4, with the measured landing scatter and small aim errors.
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { Worker, isMainThread, parentPort, workerData } = require('node:worker_threads');

const IN = 0.0254, G = 9.81, RHO = 1.204, RAD = Math.PI / 180;
const BALL_R = 1.4, BALL_M = 0.0245, BALL_AREA = Math.PI * (BALL_R * IN) ** 2;

// ---- field, FTC frame (in): x along the hives' tilt, y toward the blue hive, (0,0) the centre
const HIVE_Y = 12.75;                                 // 25.5 in between the hive centres
const PIVOT_Z = 43.95, C30 = Math.cos(30 * RAD), S30 = 0.5;
const U0 = 9.42, U1 = 21.455;                         // a cell along its hive's beam, from the pivot
const W0 = (53.5 - PIVOT_Z - U1 * S30) / C30;         // its floor, above the beam line through the pivot
const WALL_H = 7.61, PEAK_H = 14, HALF_W = 10;        // side walls, roof peak, half width
const LIP_X = U1 * C30 - W0 * S30, PEAK_X = LIP_X - PEAK_H * S30;
const CELL_X = (LIP_X + PEAK_X) / 2;                  // the middle of the opening, seen from above
const WALL = 72, ROBOT_HALF = 9;
const FLOWERS = [[-69.25, -24], [-24, 69.25], [69.25, 24], [24, -69.25]];
const INIT_X = 63;                                    // robot centre 9 in off the wall, facing its hive

// ---- robot: the exit from the point the odometry tracks. CAD: exit 105 mm ahead of the sideways pod
// and 52 mm right of the forward pod; the 21 Dec setup put those 170 mm behind and 28 mm left of it.
const EXIT_AHEAD = -2.5, EXIT_LEFT = -0.95, EXIT_Z = 10.6;

// ---- the team's reports since the new window (19-21 Dec): speed read, In / Low / High, pollen 0-3
const REPORTS = (
    '4286L3 4414I0 4329I1 4329L2 4371I3 4414I0 4286I1 4329I2 4371I3 4457I0 4329I1 4329I2 4371I3 4457H0 4414I0 ' +
    '4414H0 4371I1 4329I2 4371L3 4414I0 4371I1 4286I2 4329I3 4414I0 4371I1 4329I2 4371L3 4371I0 4286H1 4329I2 ' +
    '4414I3 4414I0 4371H1 4286I2 4371I3 4371I0 4329I1 4286I2 4371L3 4371I0 4414I0 4329I1 4329L2 4414I3 4371L0 ' +
    '4371I0 4329I1 4329I2 4457H3 4414I0 4371I1 4157I2 4414H3 4371I0 4243L1 4329I2 4371I3 4371I0 4371H0 4329I1 ' +
    '4200I2 4329L3 4371I0 4457I0 4329I1 4457I2 4329I3 4371I0 4329I1 4286I2 4329I3 4371I0 4329I1 4286I2 4414L3 ' +
    '4371L0 4371I0 4286I1 4329L2 4329I3 4414I0 4371I0 4286I1 4243I2 4457I3 4414I0 4243I1 4329I2 4371I3 4414I0 ' +
    '4286L1 4157L2 4414I3 4371I0 4371I0 4371I1 4414L2 4414L3 4371I0 4371I1 4414I2 4371I3 4371I0 4414I0 4371I0 ' +
    '4286I1 4200I2 4414L3 4414H0 4414I1 4329I2 4371L3 4371I0 4371H0 4200H1 4371I2 4371I3 4286I0 4329I0 4329I0 '
).trim().split(' ').map(s => ({ rpm: parseInt(s, 10), result: s.at(-2), pollen: +s.at(-1) }))
    .filter(r => r.rpm > 4100 && r.rpm < 4600);       // 4 more came from the cross-bar that was taken off
// Where the robot stood for them was not recorded. A tape measure fixes it: robot centre to the point on
// the floor under the hive's pivot, in inches. null = unknown, anywhere straight ahead that fits the field.
const MEASURED_SPOT_IN = null;
const SIGMA = [100, 210];                             // landing scatter (rpm), fitted; 21 Dec fit: 134

const RPM0 = 3600, RPM_STEP = 40, RPM_N = 56;         // rolling-speed grid (share x rpm)
const SHOTS = 64, AIM = [[-4, 0.25], [0, 0.5], [4, 0.25]];   // fitted shots; aim error (deg) and weight
const SPEEDS = Array.from({ length: 33 }, (_, i) => 4000 + 25 * i);
const MIN_R = 14, MAX_R = 80, BEARING_STEP = 2.5, BEARINGS = 360 / BEARING_STEP;
const SPOT_STEP = 10;                                 // a best spot every this many degrees
// Green: at least 90% of what the best spot at that speed gets, and never under 2 of 4.
const GREEN_SHARE = 0.9, GREEN_MIN = 2;

function rng(a) {
    return () => {
        a |= 0; a = a + 0x6D2B79F5 | 0;
        let t = Math.imul(a ^ a >>> 15, 1 | a);
        t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t;
        return ((t ^ t >>> 14) >>> 0) / 4294967296;
    };
}
function phi(x) {                                     // normal CDF
    const t = 1 / (1 + 0.2316419 * Math.abs(x));
    const p = Math.exp(-x * x / 2) * 0.3989423 * t *
        (0.3193815 + t * (-0.3565638 + t * (1.781478 + t * (-1.821256 + t * 1.330274))));
    return x > 0 ? 1 - p : p;
}

// Side view of one flight: horizontal and vertical inches from the exit, every 4 ms.
function flight(rollRpm, angle, spin, cd) {
    const v = rollRpm * 2 * Math.PI / 60 * 0.025 / 2, dt = 0.002, r = BALL_R * IN;
    let x = 0, z = 0, vx = v * Math.cos(angle * RAD), vz = v * Math.sin(angle * RAD);
    const surface = spin * v, out = [0, 0];
    for (let i = 1; i < 900; i++) {
        const speed = Math.hypot(vx, vz), q = 0.5 * RHO * BALL_AREA * speed / BALL_M;
        const s = surface / speed, lift = s / (2.022 * s + 0.981);
        const ax = -q * cd * vx + q * lift * vz, az = -G - q * cd * vz - q * lift * vx;
        x += (vx + ax * dt / 2) * dt; z += (vz + az * dt / 2) * dt; vx += ax * dt; vz += az * dt;
        if (i % 2 === 0) out.push(x / IN, z / IN);
        if (z < 0) break;
    }
    return Float64Array.from(out);
}

// Is a point of the opening's plane inside it? up: from the lip along the opening; margin: how far
// the pollen centre must stay from the edges.
function insideOpening(side, up, margin) {
    if (up < margin || Math.abs(side) > HALF_W - margin) return false;
    const slope = (PEAK_H - WALL_H) / HALF_W;
    return up < PEAK_H - slope * Math.abs(side) - margin * Math.hypot(1, slope);
}

// ---- which shots explain the reports
function fitShots() {
    const random = rng(33541), gauss = () => Math.sqrt(-2 * Math.log(1 - random())) * Math.cos(2 * Math.PI * random());
    const mean = [0, 1, 2, 3].map(k => {
        const a = REPORTS.filter(r => r.pollen === k);
        return a.reduce((s, r) => s + r.rpm, 0) / a.length;
    });
    const all = [];
    for (let n = 0; n < 700; n++) {
        // Launch 68 +- 2.3 deg, spin 0.81 +- 0.12: exit2d.py's contact model over unknown grip, bounce and
        // stiffness, keeping the cases whose exit speed can reach the hive.
        const angle = 67.8 + 2.3 * gauss(), spin = Math.min(1, 0.81 + 0.12 * gauss()), cd = 0.45 + 0.15 * random();
        const margin = 0.3 + 0.9 * random(), sigma = SIGMA[0] + (SIGMA[1] - SIGMA[0]) * random();
        const flights = Array.from({ length: RPM_N }, (_, i) => flight(RPM0 + i * RPM_STEP, angle, spin, cd));
        // straight in front of the cell, at several distances: which rolling speeds go in
        for (let distance = 42; distance <= INIT_X - EXIT_AHEAD + 1; distance += 2) {
            if (MEASURED_SPOT_IN !== null && Math.abs(distance + EXIT_AHEAD - MEASURED_SPOT_IN) > 1) continue;
            let lo = NaN, hi = NaN;
            flights.forEach((f, i) => {
                if (straightIn(f, distance, margin) === 0) { if (isNaN(lo)) lo = i; hi = i; }
            });
            if (isNaN(lo)) continue;
            for (let share = 0.90; share <= 1.12; share += 0.01) {
                const a = (RPM0 + (lo - 0.5) * RPM_STEP) / share, b = (RPM0 + (hi + 0.5) * RPM_STEP) / share;
                if (Math.abs((a + b) / 2 - 4380) > 250) continue;
                const [cost, shift] = explain(a, b, sigma);
                all.push({ angle, spin, cd, margin, sigma, share, distance, lo: a, hi: b, cost,
                    // pollen k lands as if it left this much faster than pollen 1's speed
                    offset: mean.map((m, k) => m - mean[0] + shift[k]) });
            }
        }
    }
    const best = Math.min(...all.map(s => s.cost));
    let total = 0;
    for (const s of all) total += Math.exp(best - s.cost);
    // systematic resampling: SHOTS equally likely shots
    const picked = [];
    let sum = 0;
    for (const s of all) {
        sum += Math.exp(best - s.cost);
        while (picked.length < SHOTS && sum > (picked.length + 0.5) / SHOTS * total) picked.push(s);
    }
    return picked;
}

// Straight shot from this far in front of the pivot: -1 low, 0 in, 1 high.
function straightIn(f, distance, margin) {
    let d0 = 1, up0 = 0;
    for (let i = 0; i < f.length; i += 2) {
        const x = distance - f[i] - LIP_X, z = EXIT_Z + f[i + 1] - 53.5;
        const d = x * C30 + z * S30, up = z * C30 - x * S30;
        if (d <= 0) {
            const at = i ? up0 + (up - up0) * d0 / (d0 - d) : up;
            return insideOpening(0, at, margin) ? 0 : at < PEAK_H / 2 ? -1 : 1;
        }
        d0 = d; up0 = up;
    }
    return -1;
}

// -log likelihood of the reports for a scoring window lo..hi (pollen 1's speed), with each later
// pollen's own shift (drawn toward 0), and those shifts.
function explain(lo, hi, sigma) {
    let cost = 0;
    const shifts = [0];
    for (let k = 0; k < 4; k++) {
        let best = Infinity, bestShift = 0;
        for (let shift = k ? -200 : 0; shift <= (k ? 200 : 0); shift += 25) {
            let c = shift * shift / (2 * 100 * 100);
            for (const r of REPORTS) {
                if (r.pollen !== k) continue;
                const low = phi((lo - r.rpm - shift) / sigma), high = 1 - phi((hi - r.rpm - shift) / sigma);
                c -= Math.log(Math.max(1e-9, r.result === 'L' ? low : r.result === 'H' ? high : 1 - low - high));
            }
            if (c < best) { best = c; bestShift = shift; }
        }
        cost += best;
        shifts[k] = bestShift;
    }
    return [cost, shifts];
}

// ---- what is in the way (hive y centre, pivot at x 0)
// A cell as a house-shaped prism grown by the pollen radius. dir: which end of the hive (+1 / -1 in x).
function hitsCell(x, y, z, hiveY, dir, raised) {
    const side = Math.abs(y - hiveY), out = x * dir, dz = z - PIVOT_Z, t = raised ? S30 : -S30;
    if (side > HALF_W + BALL_R) return false;
    const u = out * C30 + dz * t, w = dz * C30 - out * t - W0;
    if (u < U0 - BALL_R || u > U1 + BALL_R || w < -BALL_R) return false;
    const slope = (PEAK_H - WALL_H) / HALF_W;
    return w < PEAK_H - slope * side + BALL_R * Math.hypot(1, slope);
}
function nearSegment(x, y, z, a, b, r) {
    const dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
    const t = Math.max(0, Math.min(1, ((x - a[0]) * dx + (y - a[1]) * dy + (z - a[2]) * dz) / (dx * dx + dy * dy + dz * dz)));
    return Math.hypot(x - a[0] - t * dx, y - a[1] - t * dy, z - a[2] - t * dz) < r;
}
const BARS = [[[0, -13, 43], [0, 13, 43]]];           // crossbar, the frame's 4 legs, each hive's beam
for (const sx of [-1, 1]) for (const sy of [-1, 1]) BARS.push([[sx * 19, sy * 24.4, 1], [0, sy * 13.2, 44]]);
for (const y of [-HIVE_Y, HIVE_Y]) for (const t of [-1, 1]) BARS.push([[-U0 * C30, y, PIVOT_Z - t * U0 * S30], [U0 * C30, y, PIVOT_Z + t * U0 * S30]]);
function hitsFrame(x, y, z) {
    if (z > 48 || Math.abs(x) > 21 || Math.abs(y) > 27) return false;
    if (Math.abs(y) < 13 && z > 31 && z < 41 && Math.abs(x) < 6) return true;      // the BIOBUZZ panels
    return BARS.some(([a, b]) => nearSegment(x, y, z, a, b, BALL_R + 0.75));
}

// Red's hive (y -12.75), its +x cell raised. Direct shot in, whichever way blue's hive is tipped?
function goesIn(f, ex, ey, cos, sin, margin, mirror) {
    let d0 = -1, i = 0, crossed = 0, side = 0, up = 0;
    // first where it comes down through the opening's plane: most shots are decided there
    for (; i < f.length; i += 2) {
        const x = ex + f[i] * cos - LIP_X, z = EXIT_Z + f[i + 1] - 53.5, d = x * C30 + z * S30;
        if (d <= 0 && d0 > 0) {
            const k = d0 / (d0 - d), s = f[i - 2] + (f[i] - f[i - 2]) * k, h = f[i - 1] + (f[i + 1] - f[i - 1]) * k;
            side = ey + s * sin + HIVE_Y;
            up = (EXIT_Z + h - 53.5) * C30 - (ex + s * cos - LIP_X) * S30;
            crossed = i;
            if (insideOpening(side, up, margin)) break;
        }
        d0 = d;
    }
    if (!crossed || !insideOpening(side, up, margin)) return false;
    for (i = 2; i < crossed; i += 2) {
        const x = ex + f[i] * cos, y = ey + f[i] * sin, z = EXIT_Z + f[i + 1];
        if (z < 23) {
            if (FLOWERS.some(([fx, fy]) => Math.hypot(x - mirror * fx, y - fy) < 2.75 + BALL_R)) return false;
            if (z < 20) continue;
        }
        if (Math.abs(x) > 30 || Math.abs(y) > 30) continue;
        const front = (x - LIP_X) * C30 + (z - 53.5) * S30 > 0;
        if (!front && hitsCell(x, y, z, -HIVE_Y, 1, true)) return false;
        if (hitsCell(x, y, z, -HIVE_Y, -1, false) || hitsFrame(x, y, z)) return false;
        for (const dir of [-1, 1]) if (hitsCell(x, y, z, HIVE_Y, dir, true) || hitsCell(x, y, z, HIVE_Y, dir, false)) return false;
    }
    return true;
}

// The robot (18 in square) fits here: walls, and 0.5 in clear of the frame's base bars and the flowers.
function fits(x, y, heading) {
    const c = Math.cos(heading), s = Math.sin(heading), reach = ROBOT_HALF * (Math.abs(c) + Math.abs(s));
    if (Math.max(Math.abs(x), Math.abs(y)) + reach > WALL + 1e-6) return false;
    const boxes = [[0, -24.73, 19.98, 1.25], [0, 24.73, 19.98, 1.25], ...FLOWERS.map(([a, b]) => [a, b, 3.25, 3.25])];
    return !boxes.some(([bx, by, hx, hy]) => {
        const dx = bx - x, dy = by - y;
        return Math.abs(dx) < hx + reach && Math.abs(dy) < hy + reach &&
            Math.abs(dx * c + dy * s) < ROBOT_HALF + hx * Math.abs(c) + hy * Math.abs(s) &&
            Math.abs(-dx * s + dy * c) < ROBOT_HALF + hx * Math.abs(s) + hy * Math.abs(c);
    });
}

// Expected pollen in at every speed, from one spot. cell 0 = the +x cell (start side), 1 = the -x one.
// The -x cell is the same hive seen in a mirror, so only the flowers and the robot's place change.
function scoreSpot(shots, cell, range, bearing) {
    const mirror = cell ? -1 : 1, a = bearing * RAD * mirror;          // bearing: CCW from the cell's outward axis
    const x = CELL_X + range * Math.cos(a), y = -HIVE_Y + range * Math.sin(a);
    if (!fits(mirror * x, y, cell ? Math.PI - (a + Math.PI) : a + Math.PI)) return null;
    const score = new Float64Array(SPEEDS.length);
    for (const shot of shots) for (const [error, weight] of AIM) {
        const h = a + Math.PI + error * RAD, c = Math.cos(h), s = Math.sin(h), left = EXIT_LEFT * mirror;
        const ex = x + EXIT_AHEAD * c - left * s, ey = y + EXIT_AHEAD * s + left * c;
        for (let i = 0; i < RPM_N; i++) {
            if (!goesIn(shot.flights[i], ex, ey, c, s, shot.margin, mirror)) continue;
            for (let v = 0; v < SPEEDS.length; v++) score[v] += weight * shot.mass[v * RPM_N + i];
        }
    }
    return score.map(v => v / shots.length);
}
function prepare(shots) {
    for (const s of shots) {
        s.flights = Array.from({ length: RPM_N }, (_, i) => flight(RPM0 + i * RPM_STEP, s.angle, s.spin, s.cd));
        s.mass = new Float64Array(SPEEDS.length * RPM_N);              // pollen that leave in each speed bin
        SPEEDS.forEach((v, row) => {
            for (let i = 0; i < RPM_N; i++) for (const offset of s.offset) {
                const edge = e => phi(((RPM0 + (i + e) * RPM_STEP) / s.share - v - offset) / s.sigma);
                s.mass[row * RPM_N + i] += edge(0.5) - edge(-0.5);
            }
        });
    }
    return shots;
}

if (!isMainThread) {
    const shots = prepare(workerData.shots), out = [];
    for (const [cell, range, b] of workerData.spots) out.push([cell, range, b, scoreSpot(shots, cell, range, b * BEARING_STEP - 180)]);
    parentPort.postMessage(out);
} else if (require.main === module) {
    main();
}
module.exports = { fitShots, prepare, scoreSpot, flight, goesIn, SPEEDS, AIM, CELL_X, LIP_X, PEAK_X };   // for checks

async function survey(shots) {
    const spots = [];
    for (let cell = 0; cell < 2; cell++) for (let r = MIN_R; r <= MAX_R; r++) for (let b = 0; b < BEARINGS; b++) spots.push([cell, r, b]);
    const threads = Math.max(1, Math.min(9, os.cpus().length - 3));
    const parts = await Promise.all(Array.from({ length: threads }, (_, t) => new Promise((done, fail) => {
        const w = new Worker(__filename, { workerData: { shots, spots: spots.filter((_, i) => i % threads === t) } });
        w.on('message', done); w.on('error', fail);
    })));
    const map = [[], []];
    for (const [cell, r, b, score] of parts.flat()) (map[cell][r] ??= [])[b] = score;
    return map;
}

// Bearings (deg from the cell's outward axis) that are green at one range, as low / high pairs.
function arcsAt(row, v, green) {
    const at = b => { const s = row[(b + BEARINGS) % BEARINGS]; return s ? s[v] : 0; }, pairs = [];
    let low = at(0) >= green ? -180 : NaN;
    for (let b = 0; b < BEARINGS; b++) {
        const a = at(b), c = at(b + 1);
        if ((a >= green) === (c >= green)) continue;
        const deg = (b + (green - a) / (c - a)) * BEARING_STEP - 180;
        if (c >= green) low = deg;
        else { if (deg - low >= 1) pairs.push(low, deg); low = NaN; }
    }
    if (!isNaN(low)) pairs.push(low, 180);
    return pairs.map(d => Number(d.toFixed(1)));
}
// The best spot on one bearing: the middle of the ranges around the peak within 0.05 pollen of it.
function bestAt(rows, b, v, green) {
    const at = r => rows[r]?.[b]?.[v] ?? 0;
    let peak = MIN_R;
    for (let r = MIN_R; r <= MAX_R; r++) if (at(r) > at(peak)) peak = r;
    if (at(peak) < green) return null;
    let lo = peak, hi = peak;
    while (at(lo - 1) >= at(peak) - 0.05) lo--;
    while (at(hi + 1) >= at(peak) - 0.05) hi++;
    const mid = Math.round((lo + hi) / 2), range = at(mid) >= green ? mid : peak;
    return [range, at(range)];
}

async function main() {
    const t0 = Date.now(), shots = fitShots();
    const spread = f => { const a = shots.map(f).sort((x, y) => x - y); return [0.16, 0.5, 0.84].map(q => a[Math.floor(q * a.length)]); };
    const show = (name, f, digits) => console.log(name.padEnd(34), spread(f).map(v => v.toFixed(digits)).join(' / '));
    console.log(`${REPORTS.length} reports; fitted shot, 16% / middle / 84%:`);
    show('launch angle (deg)', s => s.angle, 1);
    show('exit speed / rolling speed', s => s.share, 3);
    show('usual exit to cell opening (in)', s => s.distance - CELL_X, 0);
    show('landing scatter (rpm)', s => s.sigma, 0);
    show('scoring window low (rpm)', s => s.lo, 0);
    show('scoring window high (rpm)', s => s.hi, 0);
    console.log('pollen 2-4 land like pollen 1 at', [1, 2, 3].map(k => spread(s => s.offset[k])[1].toFixed(0)).join(' / '), 'rpm');
    const map = await survey(shots);

    const presets = [];
    SPEEDS.forEach((rpm, v) => {
        let best = 0;
        for (const rows of map) for (const row of rows) for (const score of row ?? []) if (score) best = Math.max(best, score[v]);
        const green = Math.max(GREEN_MIN, GREEN_SHARE * best);
        const cells = map.map(rows => {
            const arcs = [], spots = [];
            for (let r = MIN_R; r <= MAX_R; r++) { const pairs = arcsAt(rows[r], v, green); if (pairs.length) arcs.push([r, ...pairs]); }
            for (let deg = -180; deg < 180; deg += SPOT_STEP) {
                const spot = bestAt(rows, (deg + 180) / BEARING_STEP, v, green);
                const inGreen = spot && arcs.some(a => a[0] === spot[0] && a.some((low, i) => i % 2 && low <= deg && deg <= a[i + 1]));
                if (inGreen) spots.push([deg, spot[0], Number(spot[1].toFixed(1))]);
            }
            return { arcs, spots };
        });
        const straight = cells[0].spots.find(s => s[0] === 0);
        const ranges = cells[0].arcs.filter(a => a.some((low, i) => i % 2 && low <= 0 && a[i + 1] >= 0)).map(a => a[0]);
        if (straight && cells[1].spots.some(s => s[0] === 0)) presets.push({ rpm, cells });
        console.log(`${rpm} rpm | best ${best.toFixed(2)} of 4 | ` + (straight ? `straight ${straight[1]} in, green ${ranges[0]}-${ranges.at(-1)} in` : 'nothing straight on') +
            ` | spots ${cells.map(c => c.spots.length + (c.spots.length ? ` (${c.spots[0][0]}..${c.spots.at(-1)[0]} deg)` : '')).join(' + ')}`);
    });
    if (!process.argv.includes('--dry')) write(presets);
    console.log(`${presets.length} speeds, ${presets.reduce((n, p) => n + p.cells[0].spots.length + p.cells[1].spots.length, 0)} spots, ${((Date.now() - t0) / 1000).toFixed(0)} s`);
}

function write(presets) {
    const file = path.resolve(__dirname, '../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/SimShotDatabase.java');
    const cell = c => c.arcs.map(a => a.join(' ')).join(';') + '|' + c.spots.map(s => s.join(' ')).join(';');
    const lines = text => text.match(/.{1,100}/g).map(t => `            + "${t}"`).join('\n').replace('            + ', '              ');
    fs.writeFileSync(file, `package org.firstinspires.ftc.teamcode.subsystems;

// Generated by node tools/physim/shot_presets.cjs: change the numbers there, not here.
// Inches in FTC field coordinates; ranges and bearings are from the middle of the raised cell's opening.
public final class SimShotDatabase {
    public static final double RED_INIT_X = ${INIT_X}, RED_INIT_Y = ${-HIVE_Y};
    public static final double CELL_OFFSET_IN = ${CELL_X.toFixed(2)};
    public static final double CELL_HALF_X = ${((LIP_X - PEAK_X) / 2).toFixed(2)}, CELL_HALF_Y = ${HALF_W};
    public static final double RPM_STEP = ${SPEEDS[1] - SPEEDS[0]}, RANGE_STEP_IN = 1;

    /** Pollen 1's speed. */
    static final double[] RPM = {${presets.map(p => p.rpm).join(', ')}};
    /** Green area per speed and cell (2 * speed + 0 start side, 1 far side): rows of a range, then
     *  low / high pairs of bearings in degrees CCW from the cell's outward axis. */
    static final double[][][] ARCS;
    /** Best spots per speed and cell: {bearing deg, range, pollen expected in out of 4}. */
    static final double[][][] SPOTS;

    // Text, because a Java class can't initialise this many numbers one by one: "arcs|spots".
    private static final String[] DATA = {
${presets.flatMap(p => p.cells.map((c, i) => `            // ${p.rpm} rpm, ${i ? 'far' : 'start'} side\n` + lines(cell(c)))).join(',\n')}
    };

    static {
        ARCS = new double[DATA.length][][];
        SPOTS = new double[DATA.length][][];
        for (int i = 0; i < DATA.length; i++) {
            String[] parts = DATA[i].split("[|]");
            ARCS[i] = rows(parts[0]);
            SPOTS[i] = rows(parts[1]);
        }
    }

    private SimShotDatabase() { }

    private static double[][] rows(String text) {
        String[] lines = text.split(";");
        double[][] rows = new double[lines.length][];
        for (int i = 0; i < lines.length; i++) {
            String[] numbers = lines[i].split(" ");
            rows[i] = new double[numbers.length];
            for (int j = 0; j < numbers.length; j++) rows[i][j] = Double.parseDouble(numbers[j]);
        }
        return rows;
    }
}
`);
}
