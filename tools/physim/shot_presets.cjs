// Rebuilds the TeleOp shot presets (SimShotDatabase.java):   node tools/physim/shot_presets.cjs
//
// Hive:   Competition Manual figures 9-8 to 9-11. The raised cell's opening is a house-shaped window
//         tilted 30 degrees back from vertical: 20 in wide, lip 53.5 in up, peak 65.6 in up. A pollen may touch
//         the lip, a roof edge or a wall and still end inside (hive.cjs: 3-D bounces), or hop out again.
// Shot:   the pollen leaves the CAD's exit 10.6 in up and flies with drag and topspin.
// Fit:    launch angle and exit speed are not measured. Hundreds of
//         combinations are weighed by how well they explain the team's 120 reported pollen from the wall (old grip) and
//         the 48 from 40-46 in (new grip, 24-25 Dec), and that the shots from 24-36 in on 25 Dec flew over the hive; the
//         presets average over the ones that do, so a spot is good only if it is good for all of them.
// Window: the lowest and the highest speed that go in, at every distance and angle: from the side the opening is
//         narrower and its roof lower, so it is not the wall's window moved by some rpm.
// Score:  expected pollen in, out of 4, with the measured landing scatter and small aim errors.
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { Worker, isMainThread, parentPort, workerData } = require('node:worker_threads');
const hive = require('./hive.cjs');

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
const WALL = 72;
const FLOWERS = [[-69.25, -24], [-24, 69.25], [69.25, 24], [24, -69.25]];

// ---- robot: the exit from the point the robot turns about. CAD: on the middle line of the wheels, a
// little behind their middle (1.5 in there, 2.5 in from where the 21 Dec setup turned).
const EXIT_AHEAD = -2.5, EXIT_LEFT = 0, EXIT_Z = 10.6;
// CAD outline from that same point: back plate 5.4 in behind the exit, intake out, 14.6 in wide.
const BACK = 7.95, FRONT = 12.8, HALF_WIDTH = 7.3;
const INIT_X = WALL - BACK;                           // back against the wall, facing its hive

const SEEN_OVER = 0.5;                                // how much such a shot counts against a reported one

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
// The team shot all of them with the robot's back against the field wall, straight at the hive: robot
// centre to the floor under the hive's pivot, in inches.
const REPORT_SPOT_IN = INIT_X;
// Since the new grip (23 Dec) the reports come with the place: [robot centre to opening (in), pollen 1-4]. 24 Dec: 25 rpm less than
// logged, it read too high then. The place read READS_NEAR in too close to the hive: 60.3 in from the middle with the back on the wall.
const PLACED = [
    [45.0, '4261H 4261I 4261I 4261L'], [45.1, '4218I 4304L 4218L 4218I'], [39.8, '4261H 4261I 4261I 4218H'],
    [46.4, '4237I 4325L 4329L 4407L'], [46.5, '4292I 4313I 4384L 4415I'], [45.1, '4276I 4350L 4328H 4379H'],
    [45.7, '4176L 4255L 4192H 4223H'], [45.7, '4180I 4249I 4215I 4200I'], [45.0, '4198I 4212I 4212I 4209I'],
    [45.2, '4214I 4257L 4221I 4220L'], [43.6, '4218L 4250I 4227I 4256H'], [43.2, '4185I 4242I 4223I 4270I'],
    [39.9, '4178I 4175I 4169I 4198L'],
    // 25 Dec, standing, not reported pollen by pollen: the team saw them go over the hive
    [36.5, '4162h 4168h 4160h 4220h'], [34.4, '4232h 4238h'], [34.3, '4341h 4288h 4260h 4254h'], [27.8, '4483h 4549h 4568h 4631h'],
].flatMap(([range, shots]) => shots.split(' ').map((s, pollen) => ({ range, rpm: parseInt(s, 10), result: s.at(-1).toUpperCase(), pollen, counts: s.at(-1) === 'h' ? SEEN_OVER : 1 })));
const READS_NEAR = [0.5, 2, 3.5];
// A pollen up to this much (rpm) too fast hits the cell's top edge, and this share of those drops in front of it (hive.cjs says so,
// and so do the reports: above 4300 rpm from 45 in 6 LOW, 2 HIGH, 2 IN). It was reported LOW. As in RobotConstants.
const FALLS_BACK = 0.5, FALLS_BACK_RPM = 225;
const SIGMA = [40, 210];                              // landing scatter (rpm), fitted; 21 Dec fit: 134
const STRAY = 0.3;                                    // up to this share lands badly at any speed, fitted
const BOUNCE = [0.35, 0.45, 0.55], GRIP = 0.25;       // off the hive's panels: not measured, fitted (more than 0.57 would hop out again)

const RPM0 = 3600, RPM_STEP = 40, RPM_N = 56;         // rolling-speed grid (share x rpm)
const SHOTS = 64, AIM = [[-4, 0.25], [0, 0.5], [4, 0.25]];   // fitted shots; aim error (deg) and weight
const SPEEDS = Array.from({ length: 41 }, (_, i) => 3700 + 25 * i);
const MIN_R = 14, MAX_R = 80, BEARING_STEP = 2.5, BEARINGS = 360 / BEARING_STEP;
const SPOT_STEP = 10;                                 // a best spot every this many degrees
// Green: at least 90% of what the best spot at that speed gets, and never under 2 of 4.
const GREEN_SHARE = 0.9, GREEN_MIN = 2;
// Speed by distance: the lowest and highest speed that go in at every spot, as rpm more or less than at the reports' spot.
// The light: the flywheel holds ~4700 on a charged battery with room to recover, so no green spot may need more.
const TOP_RPM = 4700, AIM_R0 = 14, AIM_R_STEP = 2, AIM_ROWS = 34, AIM_B0 = -60, AIM_B_STEP = 10, AIM_COLS = 13;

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
    const f = Float64Array.from(out);
    f.turn = surface / r;                             // topspin, rad/s
    return f;
}

// Does a pollen stay in the cell that crosses the opening's plane at (side, up) with this speed (in/s: along the floor plan
// in direction (cos, sin), and upward)? Near an edge its bounces decide, looked up for the nearest 0.5 in, 5 deg and 20 in/s.
const seen = new Map();
function stays(side, up, vh, vz, cos, sin, turn, bounce) {
    if (up < -hive.R || up > PEAK_H + hive.R || Math.abs(side) > HALF_W + hive.R) return false;
    const s = Math.round(side * 2), w = Math.round(up * 2), t = Math.round(turn / 30);
    let a = Math.round(Math.atan2(sin, -cos) / RAD / 5);
    const e = Math.round(Math.atan2(vz, vh) / RAD / 5), v = Math.max(2, Math.round(Math.hypot(vh, vz) / 20)), flip = a < 0 ? -1 : 1;
    a *= flip;
    const key = ((((((bounce * 64 + a) * 64 + e + 32) * 32 + v) * 16 + t) * 64 + flip * s + 32) * 64) + w + 8;
    let r = seen.get(key);
    if (r === undefined) {
        const ca = -Math.cos(a * 5 * RAD), sa = Math.sin(a * 5 * RAD), h = v * 20 * Math.cos(e * 5 * RAD), z = v * 20 * Math.sin(e * 5 * RAD);
        const speed = [h * ca * C30 + z * S30, h * sa, z * C30 - h * ca * S30], back = (hive.R + 0.3) / Math.max(5, -speed[0]);
        r = speed[0] < -5 && hive.follow([-speed[0] * back, flip * s / 2 - speed[1] * back, w / 2 - speed[2] * back], speed,
            [-sa * t * 30 * C30, ca * t * 30, sa * t * 30 * S30], BOUNCE[bounce], GRIP) === 0;
        seen.set(key, r);
    }
    return r;
}

// ---- which shots explain the reports
function fitShots() {
    const random = rng(33541), gauss = () => Math.sqrt(-2 * Math.log(1 - random())) * Math.cos(2 * Math.PI * random());
    const mean = [0, 1, 2, 3].map(k => {
        const a = PLACED.filter(r => r.pollen === k && r.counts === 1);
        return a.reduce((s, r) => s + r.rpm, 0) / a.length;
    });
    const all = [];
    for (let n = 0; n < 700; n++) {
        // Launch 68 +- 2.3 deg, spin 0.81 +- 0.12: exit2d.py's contact model over unknown grip, bounce and
        // stiffness, keeping the cases whose exit speed can reach the hive. Sampled wide and weighed by that (guess), so that the
        // reports can say steeper.
        const angle = 60 + 18 * random(), guess = (angle - 67.8) ** 2 / (2 * 2.3 ** 2), spin = Math.min(1, 0.81 + 0.12 * gauss()), cd = 0.45 + 0.15 * random();
        const bounce = Math.floor(BOUNCE.length * random()), sigma = SIGMA[0] + (SIGMA[1] - SIGMA[0]) * random(), stray = STRAY * random();
        const flights = Array.from({ length: RPM_N }, (_, i) => flight(RPM0 + i * RPM_STEP, angle, spin, cd));
        // straight in front of the cell: which rolling speeds go in
        for (const off of [-1, 0, 1]) {                // the wall and the CAD are good to about an inch
            const distance = REPORT_SPOT_IN - EXIT_AHEAD + off;
            const wall = straightWindow(flights, distance, bounce);
            if (!wall) continue;
            // the wall reports, whatever that grip's exit speed was
            let old = 0;
            for (let share = 0.90; share <= 1.12; share += 0.02) old += Math.exp(-explain(REPORTS, () => wall.map(e => e / share), sigma, stray)[0]);
            if (old <= 0) continue;
            for (const near of READS_NEAR) {
                const at = new Map(PLACED.map(r => [r.range, null]));
                for (const range of at.keys()) at.set(range, straightWindow(flights, range + near + CELL_X - EXIT_AHEAD, bounce));
                for (let share = 0.90; share <= 1.14; share += 0.02) {
                    const windows = new Map([...at].map(([range, w]) => [range, w && w.map(e => e / share)]));
                    const [cost, shift] = explain(PLACED, r => windows.get(r.range), sigma, stray);
                    all.push({ angle, spin, cd, bounce, sigma, stray, share, distance, lo: wall[0] / share, hi: wall[1] / share, cost: cost - Math.log(old) + guess,
                        // pollen k lands as if it left this much faster than pollen 1's speed
                        offset: mean.map((m, k) => m - mean[0] + shift[k]) });
                }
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
function straightIn(f, distance, bounce) {
    let d0 = 1, up0 = 0;
    for (let i = 0; i < f.length; i += 2) {
        const x = distance - f[i] - LIP_X, z = EXIT_Z + f[i + 1] - 53.5;
        const d = x * C30 + z * S30, up = z * C30 - x * S30;
        if (d <= 0) {
            const at = i ? up0 + (up - up0) * d0 / (d0 - d) : up;
            return i && stays(0, at, (f[i] - f[i - 2]) / 0.004, (f[i + 1] - f[i - 1]) / 0.004, -1, 0, f.turn, bounce) ? 0 : at < PEAK_H / 2 ? -1 : 1;
        }
        d0 = d; up0 = up;
    }
    return -1;
}

// The rolling speeds that go in from there: [lowest, highest], or null.
function straightWindow(flights, distance, bounce) {
    let lo = NaN, hi = NaN;
    flights.forEach((f, i) => { if (straightIn(f, distance, bounce) === 0) { if (isNaN(lo)) lo = i; hi = i; } });
    return isNaN(lo) ? null : [RPM0 + (lo - 0.5) * RPM_STEP, RPM0 + (hi + 0.5) * RPM_STEP];
}

// -log likelihood of the reports for their scoring windows (windowOf(report) = [low, high] of pollen 1's speed, null: nothing goes in
// from there), with each later pollen's own shift (drawn toward 0), and those shifts.
function explain(reports, windowOf, sigma, stray) {
    let cost = 0;
    const shifts = [0];
    for (let k = 0; k < 4; k++) {
        let best = Infinity, bestShift = 0;
        for (let shift = k ? -200 : 0; shift <= (k ? 200 : 0); shift += 25) {
            let c = shift * shift / (2 * 100 * 100);
            for (const r of reports) {
                if (r.pollen !== k) continue;
                const w = windowOf(r), low = w ? phi((w[0] - r.rpm - shift) / sigma) : 0.6, high = w ? 1 - phi((w[1] - r.rpm - shift) / sigma) : 0.4;
                const back = w ? FALLS_BACK * (high - 1 + phi((w[1] + FALLS_BACK_RPM - r.rpm - shift) / sigma)) : 0;
                const p = r.result === 'L' ? [low + back, 0.45] : r.result === 'H' ? [high - back, 0.25] : [1 - low - high, 0.3];
                c -= (r.counts ?? 1) * Math.log(Math.max(1e-9, (1 - stray) * p[0] + stray * p[1]));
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
function goesIn(f, ex, ey, cos, sin, bounce, mirror) {
    let d0 = -1, i = 0, crossed = 0, side = 0, up = 0;
    // first where it comes down through the opening's plane: most shots are decided there
    for (; i < f.length; i += 2) {
        const x = ex + f[i] * cos - LIP_X, z = EXIT_Z + f[i + 1] - 53.5, d = x * C30 + z * S30;
        if (d <= 0 && d0 > 0) {
            const k = d0 / (d0 - d), s = f[i - 2] + (f[i] - f[i - 2]) * k, h = f[i - 1] + (f[i + 1] - f[i - 1]) * k;
            side = ey + s * sin + HIVE_Y;
            up = (EXIT_Z + h - 53.5) * C30 - (ex + s * cos - LIP_X) * S30;
            crossed = i;
            if (stays(side, up, (f[i] - f[i - 2]) / 0.004, (f[i + 1] - f[i - 1]) / 0.004, cos, sin, f.turn, bounce)) break;
            crossed = 0;
        }
        d0 = d;
    }
    if (!crossed) return false;
    for (i = 2; i < crossed; i += 2) {
        const x = ex + f[i] * cos, y = ey + f[i] * sin, z = EXIT_Z + f[i + 1];
        if (z < 23) {
            if (FLOWERS.some(([fx, fy]) => Math.hypot(x - mirror * fx, y - fy) < 2.75 + BALL_R)) return false;
            if (z < 20) continue;
        }
        if (Math.abs(x) > 30 || Math.abs(y) > 30) continue;
        const front = (x - LIP_X) * C30 + (z - 53.5) * S30 > -BALL_R;     // at its opening: stays() has decided
        if (!front && hitsCell(x, y, z, -HIVE_Y, 1, true)) return false;
        if (hitsCell(x, y, z, -HIVE_Y, -1, false) || hitsFrame(x, y, z)) return false;
        for (const dir of [-1, 1]) if (hitsCell(x, y, z, HIVE_Y, dir, true) || hitsCell(x, y, z, HIVE_Y, dir, false)) return false;
    }
    return true;
}

// The robot fits here: walls, and 0.5 in clear of the frame's base bars and the flowers. The green area
// allows SLACK more: the position is not perfect, and a robot against the wall must not read red.
const SLACK = 3;
function fits(x, y, heading, slack) {
    const c = Math.cos(heading), s = Math.sin(heading), ahead = (FRONT - BACK) / 2, half = (FRONT + BACK) / 2;
    x += ahead * c - EXIT_LEFT * s; y += ahead * s + EXIT_LEFT * c;      // the middle of its outline
    const rx = half * Math.abs(c) + HALF_WIDTH * Math.abs(s), ry = half * Math.abs(s) + HALF_WIDTH * Math.abs(c);
    if (Math.max(Math.abs(x) + rx, Math.abs(y) + ry) > WALL + 0.05 + slack) return false;
    const boxes = [[0, -24.73, 19.98, 1.25], [0, 24.73, 19.98, 1.25], ...FLOWERS.map(([a, b]) => [a, b, 3.25, 3.25])];
    return !boxes.some(([bx, by, hx, hy]) => {
        const dx = bx - x, dy = by - y;
        return Math.abs(dx) < hx + rx - slack && Math.abs(dy) < hy + ry - slack &&
            Math.abs(dx * c + dy * s) < half - slack + hx * Math.abs(c) + hy * Math.abs(s) &&
            Math.abs(-dx * s + dy * c) < HALF_WIDTH - slack + hx * Math.abs(s) + hy * Math.abs(c);
    });
}

// Expected pollen in at every speed, from one spot. cell 0 = the +x cell (start side), 1 = the -x one,
// 2 = the +x cell without asking whether the robot fits there.
// The -x cell is the same hive seen in a mirror, so only the flowers and the robot's place change.
function scoreSpot(shots, cell, range, bearing) {
    const mirror = cell === 1 ? -1 : 1, a = bearing * RAD * mirror;          // bearing: CCW from the cell's outward axis
    const x = CELL_X + range * Math.cos(a), y = -HIVE_Y + range * Math.sin(a);
    const heading = cell === 1 ? -a : a + Math.PI;
    if (cell !== 2 && !fits(mirror * x, y, heading, SLACK)) return null;
    const score = new Float64Array(SPEEDS.length), windows = [];
    for (const shot of shots) { const inside = new Float64Array(RPM_N); windows.push(inside); for (const [error, weight] of AIM) {
        const h = a + Math.PI + error * RAD, c = Math.cos(h), s = Math.sin(h), left = EXIT_LEFT * mirror;
        const ex = x + EXIT_AHEAD * c - left * s, ey = y + EXIT_AHEAD * s + left * c;
        for (let i = 0; i < RPM_N; i++) {
            if (!goesIn(shot.flights[i], ex, ey, c, s, shot.bounce, mirror)) continue;
            inside[i] += weight;
            for (let v = 0; v < SPEEDS.length; v++) score[v] += weight * (1 - shot.stray) * shot.mass[v * RPM_N + i];
        }
    } }
    // strays land anywhere, whatever the speed: three of ten still go in
    const stray = shots.reduce((t, shot) => t + shot.stray, 0);
    if (score.some(v => v > 0)) for (let v = 0; v < SPEEDS.length; v++) score[v] += 4 * 0.3 * stray;
    const mean = score.map(v => v / shots.length);
    mean.fits = cell === 2 || fits(mirror * x, y, heading, 0);
    if (cell === 2) mean.windows = shots.map((shot, n) => windowOf(windows[n], shot.share));
    return mean;
}
// The longest run of speeds that go in from here with at least half of the aim errors: [lowest, highest] rpm, or null.
function windowOf(inside, share) {
    let best = null;
    for (let i = 0; i < RPM_N; i++) {
        if (inside[i] < 0.5) continue;
        let j = i, sum = 0;
        while (j < RPM_N && inside[j] >= 0.5) sum += inside[j++];
        if (!best || sum > best[2]) best = [i, j - 1, sum];
        i = j;
    }
    return best && [(RPM0 + (best[0] - 0.5) * RPM_STEP) / share, (RPM0 + (best[1] + 0.5) * RPM_STEP) / share];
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
    for (const [cell, range, b] of workerData.spots) {
        const score = scoreSpot(shots, cell, range, b * BEARING_STEP - 180);
        out.push([cell, range, b, score, score?.fits, score?.windows]);
    }
    parentPort.postMessage(out);
} else if (require.main === module) {
    main();
}
module.exports = { fitShots, prepare, scoreSpot, bestSpeed, flight, goesIn, SPEEDS, AIM, CELL_X, LIP_X, PEAK_X, REPORT_SPOT_IN };   // for checks

async function survey(shots) {
    const spots = [];
    for (let cell = 0; cell < 2; cell++) for (let r = MIN_R; r <= MAX_R; r++) for (let b = 0; b < BEARINGS; b++) spots.push([cell, r, b]);
    for (let i = 0; i < AIM_ROWS; i++) for (let j = 0; j < AIM_COLS; j++) spots.push([2, AIM_R0 + i * AIM_R_STEP, (AIM_B0 + j * AIM_B_STEP + 180) / BEARING_STEP]);
    const threads = Math.max(1, Math.min(9, os.cpus().length - 3));
    const parts = await Promise.all(Array.from({ length: threads }, (_, t) => new Promise((done, fail) => {
        const w = new Worker(__filename, { workerData: { shots, spots: spots.filter((_, i) => i % threads === t) } });
        w.on('message', done); w.on('error', fail);
    })));
    const map = [[], [], []];
    for (const [cell, r, b, score, fits, windows] of parts.flat()) {
        if (score) Object.assign(score, { fits, windows });
        (map[cell][r] ??= [])[b] = score;
    }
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
// The best spot on one bearing where the robot fits: the middle of the ranges around the peak within
// 0.05 pollen of it.
function bestAt(rows, b, v, green) {
    const at = r => { const s = rows[r]?.[b]; return s && s.fits ? s[v] : 0; };
    let peak = MIN_R;
    for (let r = MIN_R; r <= MAX_R; r++) if (at(r) > at(peak)) peak = r;
    if (at(peak) < green) return null;
    let lo = peak, hi = peak;
    while (at(lo - 1) >= at(peak) - 0.05) lo--;
    while (at(hi + 1) >= at(peak) - 0.05) hi++;
    const mid = Math.round((lo + hi) / 2), range = at(mid) >= green ? mid : peak;
    return [range, at(range)];
}

// The middle of the speeds within 0.05 pollen of the best one, up to TOP_RPM: [rpm, pollen in].
function bestSpeed(score) {
    const top = SPEEDS.indexOf(TOP_RPM);
    let m = 0;
    for (let v = 0; v <= top; v++) if (score[v] > score[m]) m = v;
    let a = m, b = m;
    while (a > 0 && score[a - 1] >= score[m] - 0.05) a--;
    while (b < top && score[b + 1] >= score[m] - 0.05) b++;
    return [(SPEEDS[a] + SPEEDS[b]) / 2, score[m]];
}
// The window's lowest (edge 0) or highest (edge 1) speed per range (rows) and bearing (columns), rpm more than at the reports'
// spot: the middle of what the fitted shots say, each against its own window there. Spots where half of them can't go in
// at all take their neighbour's, so the flywheel never jumps while driving through them.
function windowTable(rows, wall, edge) {
    const grid = Array.from({ length: AIM_ROWS }, (_, i) => Array.from({ length: AIM_COLS }, (_, j) => {
        const windows = rows[AIM_R0 + i * AIM_R_STEP][(AIM_B0 + j * AIM_B_STEP + 180) / BEARING_STEP].windows;
        const d = windows.map((w, n) => w && w[edge] - wall[n][edge]).filter(v => v !== null).sort((x, y) => x - y);
        return d.length > windows.length / 2 ? d[d.length >> 1] : NaN;
    }));
    const fill = (line, get, set) => {                // nearest known value along one line
        const known = line.filter(i => !isNaN(get(i)));
        if (known.length) line.filter(i => isNaN(get(i))).map(i => [i, get(known.reduce((a, b) => Math.abs(b - i) < Math.abs(a - i) ? b : a))]).forEach(([i, v]) => set(i, v));
    };
    const all = n => Array.from({ length: n }, (_, i) => i);
    for (const j of all(AIM_COLS)) fill(all(AIM_ROWS), i => grid[i][j], (i, v) => { grid[i][j] = v; });
    for (const i of all(AIM_ROWS)) fill(all(AIM_COLS), j => grid[i][j], (j, v) => { grid[i][j] = v; });
    const at = (i, j) => grid[Math.max(0, Math.min(AIM_ROWS - 1, i))][Math.max(0, Math.min(AIM_COLS - 1, j))];
    return grid.map((row, i) => row.map((_, j) => {    // smoothed over the neighbours
        let sum = 0;
        for (const [di, wi] of [[-1, 1], [0, 2], [1, 1]]) for (const [dj, wj] of [[-1, 1], [0, 2], [1, 1]]) sum += wi * wj * at(i + di, j + dj);
        return sum / 16;
    }));
}

// How much the fitted shots disagree on the middle of that window at each range (rpm, one sigma), straight on to 40 deg.
function unsureRow(rows, wall) {
    let last = 0;
    return Array.from({ length: AIM_ROWS }, (_, i) => AIM_ROWS - 1 - i).map(i => {      // from far to close, where fewer shots go in
        const all = [];
        for (let deg = -40; deg <= 40; deg += AIM_B_STEP) {
            const windows = rows[AIM_R0 + i * AIM_R_STEP][(deg + 180) / BEARING_STEP].windows;
            const d = windows.map((w, n) => w && (w[0] + w[1] - wall[n][0] - wall[n][1]) / 2).filter(v => v !== null).sort((x, y) => x - y);
            if (d.length > windows.length / 2) all.push((d[Math.floor(0.84 * d.length)] - d[Math.floor(0.16 * d.length)]) / 2);
        }
        return last = all.length ? all.reduce((a, b) => a + b, 0) / all.length : last;
    }).reverse().map(Math.round);
}

async function main() {
    const t0 = Date.now(), shots = fitShots();
    const spread = f => { const a = shots.map(f).sort((x, y) => x - y); return [0.16, 0.5, 0.84].map(q => a[Math.floor(q * a.length)]); };
    const show = (name, f, digits) => console.log(name.padEnd(34), spread(f).map(v => v.toFixed(digits)).join(' / '));
    console.log(`${REPORTS.length} + ${PLACED.length} reports; fitted shot, 16% / middle / 84%:`);
    show('launch angle (deg)', s => s.angle, 1);
    show('exit speed / rolling speed', s => s.share, 3);
    show('landing scatter (rpm)', s => s.sigma, 0);
    show('scoring window low (rpm)', s => s.lo, 0);
    show('scoring window high (rpm)', s => s.hi, 0);
    console.log('pollen 2-4 land like pollen 1 at', [1, 2, 3].map(k => spread(s => s.offset[k])[1].toFixed(0)).join(' / '), 'rpm');
    const [start, far, free] = await survey(shots), map = [start, far];

    // speed by distance
    const wall = REPORT_SPOT_IN - CELL_X, k = (wall - AIM_R0) / AIM_R_STEP, i0 = Math.floor(k);
    const mid = -AIM_B0 / AIM_B_STEP, straight = [46, 48, 50].map(r => free[r][180 / BEARING_STEP].windows);
    const wallWindow = shots.map((_, n) => [0, 1].map(e => straight.reduce((t, w) => t + w[n][e], 0) / straight.length));
    const tables = [0, 1].map(e => {                   // exactly 0 at the wall
        const t = windowTable(free, wallWindow, e), zero = t[i0][mid] + (k - i0) * (t[i0 + 1][mid] - t[i0][mid]);
        return t.map(row => row.map(v => Math.round(v - zero)));
    });
    const unsure = unsureRow(free, wallWindow);
    const width = wallWindow.map(w => w[1] - w[0]).sort((x, y) => x - y)[shots.length >> 1];
    const anySpeed = map.map(rows => {
        const best = rows.map(row => row?.map(score => score && Object.assign([bestSpeed(score)[1]], { fits: score.fits }))), arcs = [], spots = [];
        for (let r = MIN_R; r <= MAX_R; r++) { const pairs = arcsAt(best[r], 0, GREEN_MIN); if (pairs.length) arcs.push([r, ...pairs]); }
        for (let deg = -180; deg < 180; deg += SPOT_STEP) {
            const spot = bestAt(best, (deg + 180) / BEARING_STEP, 0, GREEN_MIN);
            if (spot && arcs.some(a => a[0] === spot[0] && a.some((low, i) => i % 2 && low <= deg && deg <= a[i + 1]))) spots.push([deg, spot[0], Number(spot[1].toFixed(1))]);
        }
        return { arcs, spots };
    });
    console.log(`window by distance: reports' spot ${wall.toFixed(1)} in from the opening, ${width.toFixed(0)} rpm wide there; lowest / highest speed against there:`);
    for (const deg of [0, 30, 60]) for (let r = 26; r <= 62; r += 4) {
        const [rpm, pollen] = bestSpeed(free[r][(180 + deg) / BEARING_STEP]), [lo, hi] = tables.map(t => t[(r - AIM_R0) / AIM_R_STEP][mid + deg / AIM_B_STEP]);
        console.log(`  ${deg} deg, ${r} in: ${lo} / ${hi} rpm, ${(width + hi - lo).toFixed(0)} wide | best single speed ${rpm}, ${pollen.toFixed(2)} of 4`);
    }
    anySpeed.forEach((c, i) => {
        const ranges = c.arcs.filter(a => a.some((low, i) => i % 2 && low <= 0 && a[i + 1] >= 0)).map(a => a[0]);
        console.log(`  ${i ? 'far' : 'start'} side green ${ranges[0]}-${ranges.at(-1)} in straight on, ${c.arcs[0][0]}-${c.arcs.at(-1)[0]} in overall, ${c.spots.length} spots (${c.spots[0][0]}..${c.spots.at(-1)[0]} deg)`);
    });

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
    const wallRpm = wallWindow.map(w => (w[0] + w[1]) / 2).sort((x, y) => x - y)[shots.length >> 1];
    if (!process.argv.includes('--dry')) write(presets, anySpeed, tables, wall, width, unsure, wallRpm);
    console.log(`${presets.length} speeds, ${presets.reduce((n, p) => n + p.cells[0].spots.length + p.cells[1].spots.length, 0)} spots, ${((Date.now() - t0) / 1000).toFixed(0)} s`);
}

function write(presets, anySpeed, tables, wall, width, unsure, wallRpm) {
    const file = path.resolve(__dirname, '../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/SimShotDatabase.java');
    const cell = c => c.arcs.map(a => a.join(' ')).join(';') + '|' + c.spots.map(s => s.join(' ')).join(';');
    const lines = text => text.match(/.{1,100}/g).map(t => `            + "${t}"`).join('\n').replace('            + ', '              ');
    fs.writeFileSync(file, `package org.firstinspires.ftc.teamcode.subsystems;

// Generated by node tools/physim/shot_presets.cjs: change the numbers there, not here.
// Inches in FTC field coordinates; ranges and bearings are from the middle of the raised cell's opening.
public final class SimShotDatabase {
    /** Robot centre with its back against the wall, straight at the red hive: INIT there without a field
     *  reference. The team's reports, which the scoring window learned from, were shot there too. */
    public static final double RED_INIT_X = ${INIT_X}, RED_INIT_Y = ${-HIVE_Y};
    public static final double WALL_RANGE_IN = ${wall.toFixed(2)};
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

    /** The same for the best speed at each spot (0 start side, 1 far side): green = 2 of 4 or more. */
    static final double[][][] ANY_ARCS, ANY_SPOTS;
    /** Between the lowest and the highest speed that go in straight on from WALL_RANGE_IN (rpm): the hive's shape and the
     *  bounces off its edges say so, for the fitted shots. */
    public static final double WALL_WINDOW_RPM = ${width.toFixed(0)};
    /** The middle of it by these flights. The robot learns its own (ShotWindow): RPM below is meant against this. */
    public static final double WALL_RPM = ${wallRpm.toFixed(0)};
    /** The lowest and the highest speed that go in from everywhere, rpm more than there. Rows: range, from SPEED_R0 every
     *  SPEED_R_STEP; columns: bearing, from SPEED_B0 every SPEED_B_STEP degrees. */
    static final double SPEED_R0 = ${AIM_R0}, SPEED_R_STEP = ${AIM_R_STEP}, SPEED_B0 = ${AIM_B0}, SPEED_B_STEP = ${AIM_B_STEP};
    static final short[][] LOWEST = {
${tables[0].map(row => `            {${row.join(', ')}}`).join(',\n')}
    }, HIGHEST = {
${tables[1].map(row => `            {${row.join(', ')}}`).join(',\n')}
    };
    /** How much the fitted shots disagree on that at each range (rpm, one sigma). */
    static final short[] UNSURE = {${unsure.join(', ')}};

    // Text, because a Java class can't initialise this many numbers one by one: "arcs|spots".
    private static final String[] DATA = {
${presets.flatMap(p => p.cells.map((c, i) => `            // ${p.rpm} rpm, ${i ? 'far' : 'start'} side\n` + lines(cell(c)))).join(',\n')},
${anySpeed.map((c, i) => `            // best speed, ${i ? 'far' : 'start'} side\n` + lines(cell(c))).join(',\n')}
    };

    static {
        int fixed = 2 * RPM.length;
        ARCS = new double[fixed][][];
        SPOTS = new double[fixed][][];
        ANY_ARCS = new double[2][][];
        ANY_SPOTS = new double[2][][];
        for (int i = 0; i < DATA.length; i++) {
            String[] parts = DATA[i].split("[|]");
            (i < fixed ? ARCS : ANY_ARCS)[i < fixed ? i : i - fixed] = rows(parts[0]);
            (i < fixed ? SPOTS : ANY_SPOTS)[i < fixed ? i : i - fixed] = rows(parts[1]);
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
