// Run with Node to rebuild the TeleOp preset table from the BioBuzz match simulator.
const fs = require('node:fs');
const path = require('node:path');
const html = fs.readFileSync(path.join(__dirname, 'gamesim2d.html'), 'utf8');
const core = html.match(/\/\*CORE-START\*\/([\s\S]+?)\/\*CORE-END\*\//)[1];
const { Match, DT, IN, HALF, FIELD, STATICS, overlap, mulberry32, ourExitV, CELL_HW, CELL_IN, CELL_OUT } =
    new Function(core + '\nreturn { Match, DT, IN, HALF, FIELD, STATICS, overlap, mulberry32, ourExitV, CELL_HW, CELL_IN, CELL_OUT };')();

const match = new Match({est: {voc: 13.45}});
const bot = match.ours;
const hive = match.hives[bot.alliance];
const start = bot.s.pos;
const bursts = 48;
match.bots = [bot]; // Survey a stationary robot on a clear field.

// Record launches once per speed so every candidate gets the same seeded bursts.
function launches(rpm) {
    const samples = [];
    match.rand = mulberry32(33541);
    bot.b.x = bot.b.y = bot.b.h = 0;
    for (let trial = 0; trial < bursts; trial++) {
        bot.held = Array.from({length: 4}, () => match.newBall('pollen', null, 0, 0));
        const balls = bot.held.slice();
        Object.assign(bot.fly, {aim: rpm, w: rpm, n: 0, last: -1, on: true, burst: true});
        for (let tick = 0; bot.held.length && tick * DT < 4; tick++) {
            match.t = tick * DT;
            match.flywheel(bot, match.t, true);
        }
        if (bot.held.length) throw Error('Incomplete burst at ' + rpm);
        samples.push(...balls);
    }
    return samples;
}

// On the line through our hive, compare whole-inch robot-centre positions.
// Stop on the descent below the rim: a rebound from the floor is not a scoring shot.
function bestPoint(up, samples) {
    hive.up = up;
    const [cx, cy] = match.cellCentre(hive);
    const heading = -up * Math.PI / 2;
    let bestScore = 0, bestY;
    for (let range = 15; range <= 55; range++) {
        const y = cy + up * range * IN;
        Object.assign(bot.b, {x: cx, y, h: heading});
        if (Math.abs(y) + HALF + IN > FIELD || STATICS.some(s => overlap(bot.b, s))) continue;
        let score = 0;
        for (const sample of samples) {
            // Launch samples face +x. Rotate them to face the chosen cell.
            const b = {...sample, x: cx, y, vx: up * sample.vy, vy: -up * sample.vx,
                hx: up * sample.hy, hy: -up * sample.hx};
            for (let tick = 0; tick * DT < 2 && b.st === 'air'; tick++) {
                match.t = tick * DT;
                match.airStep(b, match.t);
                if (b.vz < 0 && b.z < match.est.cellH * IN - b.r) break;
            }
            if (hive.cell.length && hive.cell.pop() === b) score++;
            match.hives.blue.cell.length = 0;
        }
        if (score > bestScore) { bestScore = score; bestY = y; }
    }
    if (!bestScore) throw Error('No scoring point for cell ' + up);
    return {forward: bestY / IN - start[1], radius: Math.round(Math.abs(bestY - cy) / IN), score: bestScore};
}

// Test a stationary, aimed robot against the same walls, hive supports, flowers and
// airborne cell collisions as the match simulator. Angles are CCW from the outward
// cell axis. Rotation into FTC coordinates and the blue alliance preserves angles.
const probe = match.newBall('pollen', null, 0, 0);
function canShoot(rpm, range, degrees) {
    const [cx, cy] = match.cellCentre(hive);
    const angle = hive.up * Math.PI / 2 + degrees * Math.PI / 180;
    const c = Math.cos(angle), s = Math.sin(angle);
    const x = cx + range * IN * c, y = cy + range * IN * s;
    const extent = HALF * (Math.abs(c) + Math.abs(s));
    if (Math.max(Math.abs(x), Math.abs(y)) + extent > FIELD) return false;
    Object.assign(bot.b, {x, y, h: angle + Math.PI});
    if (STATICS.some(obstacle => overlap(bot.b, obstacle))) return false;

    // The opposing hive can tip independently. Require a direct shot in either state.
    const speed = ourExitV(rpm);
    for (const otherUp of [-1, 1]) {
        match.hives.blue.up = otherUp;
        match.t = 0;
        match.launch(bot, probe, speed, match.est.angle, bot.b.h, match.est.exitH * IN, speed / probe.r);
        for (let tick = 0; tick * DT < 2 && probe.st === 'air'; tick++) {
            match.t = tick * DT;
            const vx = probe.vx, vy = probe.vy, vz = probe.vz;
            match.airStep(probe, match.t);
            if (probe.st === 'cell') break;
            // Reject a bounce or a shot already below the opening on the way down.
            if (Math.hypot(probe.vx - vx, probe.vy - vy, probe.vz - vz) > 0.1 ||
                    (probe.vz < 0 && probe.z < match.est.cellH * IN - probe.r)) return false;
        }
        match.hives.blue.cell.length = 0;
        if (hive.cell.pop() !== probe) return false;
    }
    return true;
}

// Each row describes the accessible arcs at one radius. A boundary between a
// passing and failing degree is refined to 0.01 degree for continuous lookup.
function survey(rpm, up, radius) {
    hive.up = up;
    const rows = [];
    for (let range = radius - 2; range <= radius + 2; range++) {
        const spans = [];
        let valid = canShoot(rpm, range, -180);
        if (valid) spans.push(-180);
        for (let degrees = -179; degrees <= 180; degrees++) {
            const next = canShoot(rpm, range, degrees);
            if (next === valid) continue;
            let low = degrees - 1, high = degrees;
            for (let k = 0; k < 8; k++) {
                const mid = (low + high) / 2;
                if (canShoot(rpm, range, mid) === valid) low = mid;
                else high = mid;
            }
            spans.push(Number((valid ? low : high).toFixed(2)));
            valid = next;
        }
        if (valid) spans.push(180);
        if (spans.length) rows.push(`            {${[range, ...spans].join(', ')}}`);
    }
    match.hives.blue.up = 1;
    if (!rows.length) throw Error('No reachable angles at ' + rpm);
    return '        {\n' + rows.join(',\n') + '\n        }';
}

// Red's simulated INIT faces +field Y along its hive centreline. A 180-degree
// rotation of that entire setup for blue gives identical INIT-relative poses.
if (start[0] !== hive.x / IN || start[2] !== Math.PI / 2) throw Error('Review the new INIT frame');
hive.cell.length = 0;
const rows = [], scans = [];
for (let rpm = 4100; rpm <= 5000; rpm += 100) {
    const samples = launches(rpm);
    const near = bestPoint(-1, samples), far = bestPoint(1, samples);
    scans.push(survey(rpm, -1, near.radius), survey(rpm, 1, far.radius));
    rows.push(`        {${rpm}, ${near.forward.toFixed(2)}, ${far.forward.toFixed(2)}}`);
    console.log(`${rpm} rpm | start side ${near.forward.toFixed(2)} in (${near.score}/${samples.length}) | far side ${far.forward.toFixed(2)} in (${far.score}/${samples.length})`);
}
const file = path.resolve(__dirname, '../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/SimShotDatabase.java');
fs.writeFileSync(file, `package org.firstinspires.ftc.teamcode.subsystems;

// Generated by node tools/physim/shot_presets.cjs. Distances are inches from INIT.
public final class SimShotDatabase {
    // Sim +X points toward blue (FTC +Y), so sim +Y points toward FTC -X.
    public static final double RED_INIT_X = ${-start[1]}, RED_INIT_Y = ${start[0]};
    public static final double CELL_OFFSET_IN = ${Math.abs(match.cellCentre(hive)[1] / IN).toFixed(2)};
    public static final double CELL_HALF_X = ${((CELL_OUT - CELL_IN) / (2 * IN)).toFixed(2)}, CELL_HALF_Y = ${CELL_HW / IN};
    // Burst start rpm, forward to start-side point, forward to far-side point.
    static final double[][] POINTS = {
${rows.join(',\n')}
    };
    // Start side then far side per RPM. Each row: radius in inches, then pairs
    // of reachable angles in degrees CCW from this cell's outward axis.
    static final double[][][] ARCS = {
${scans.join(',\n')}
    };
}
`);
