// One pollen meeting the raised hive cell, with bounces: used by shot_presets.cjs.      node tools/physim/hive.cjs  = its own checks
//
// The cell (Competition Manual figures 9-9 to 9-11): a house-shaped tunnel 20 in wide, 14 in high, 12 in deep, closed at the
// back, tilted 30 degrees so that the opening looks up and out. The pollen is a hollow plastic ball (2.8 in, 24.5 g) that
// arrives with topspin. It may touch the lip, a roof edge or a wall and still end inside, or hop out again.
//
// Cell frame (in): u = out of the cell along its floor (opening at 0, back at -DEPTH), s = sideways, w = up from the floor.
// Not measured: how bouncy (bounce = speed after / before) and how grippy (grip = friction) pollen and panels are.
const R = 1.4, DEPTH = 12.035, HALF_W = 10, WALL_H = 7.61, PEAK_H = 14, S30 = 0.5, C30 = Math.cos(Math.PI / 6);
const G = 386.1;                                        // in/s2

// panels as flat polygons: corners [u, s, w] in order
const PANELS = [
    [[-DEPTH, -HALF_W, 0], [0, -HALF_W, 0], [0, HALF_W, 0], [-DEPTH, HALF_W, 0]],                                        // floor
    [[-DEPTH, -HALF_W, 0], [0, -HALF_W, 0], [0, -HALF_W, WALL_H], [-DEPTH, -HALF_W, WALL_H]],                            // sides
    [[-DEPTH, HALF_W, 0], [0, HALF_W, 0], [0, HALF_W, WALL_H], [-DEPTH, HALF_W, WALL_H]],
    [[-DEPTH, -HALF_W, WALL_H], [0, -HALF_W, WALL_H], [0, 0, PEAK_H], [-DEPTH, 0, PEAK_H]],                              // roof
    [[-DEPTH, HALF_W, WALL_H], [0, HALF_W, WALL_H], [0, 0, PEAK_H], [-DEPTH, 0, PEAK_H]],
    [[-DEPTH, -HALF_W, 0], [-DEPTH, HALF_W, 0], [-DEPTH, HALF_W, WALL_H], [-DEPTH, 0, PEAK_H], [-DEPTH, -HALF_W, WALL_H]],  // back
].map(c => {
    const e = sub(c[1], c[0]), n = unit(cross(e, sub(c[2], c[0])));
    return { c, n, edges: c.map((a, i) => { const b = c[(i + 1) % c.length], d = sub(b, a); return { a, d, l2: dot(d, d), out: null }; }) };
});
for (const p of PANELS) {                               // which side of each edge is off the panel
    const m = p.c.reduce((a, b) => [a[0] + b[0] / p.c.length, a[1] + b[1] / p.c.length, a[2] + b[2] / p.c.length], [0, 0, 0]);
    for (const e of p.edges) { let o = cross(e.d, p.n); if (dot(o, sub(m, e.a)) > 0) o = o.map(v => -v); e.out = o; }
}
function sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
function dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
function cross(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }
function unit(a) { const l = Math.sqrt(dot(a, a)); return [a[0] / l, a[1] / l, a[2] / l]; }

// Vector from the nearest point of a panel to the ball's centre, or null when it is farther than R.
function toBall(p, x) {
    const h = (x[0] - p.c[0][0]) * p.n[0] + (x[1] - p.c[0][1]) * p.n[1] + (x[2] - p.c[0][2]) * p.n[2];
    if (Math.abs(h) >= R) return null;
    let best = null, d2 = R * R, off = false;
    for (const e of p.edges) {
        const q = sub(x, e.a);
        if (dot(q, e.out) <= 0) continue;
        off = true;
        const t = Math.max(0, Math.min(1, dot(q, e.d) / e.l2)), v = [q[0] - t * e.d[0], q[1] - t * e.d[1], q[2] - t * e.d[2]], l = dot(v, v);
        if (l < d2) { d2 = l; best = v; }
    }
    return off ? best : [p.n[0] * h, p.n[1] * h, p.n[2] * h];
}

/**
 * x, v, spin: place (in), speed (in/s) and turning (rad/s) in the cell frame. Returns 0 = stays in the cell, -1 = ends in
 * front of or under it, 1 = goes over or past it. touched[0] = how often it hit a panel.
 */
function follow(x, v, spin, bounce, grip, touched) {
    x = x.slice(); v = v.slice(); spin = spin.slice();
    const dt = 0.001;
    let hits = 0, below = 0;
    for (let i = 0; i < 2500; i++) {
        v[0] -= G * S30 * dt; v[2] -= G * C30 * dt;
        x[0] += v[0] * dt; x[1] += v[1] * dt; x[2] += v[2] * dt;
        const over = x[1] > HALF_W + 3 || x[1] < -HALF_W - 3 || x[2] > PEAK_H + 3;
        if (over && (x[0] < 0 || x[2] < 0)) { if (touched) touched[0] = hits; return 1; }
        if (x[2] < -3) { if (touched) touched[0] = hits; return -1; }
        if (x[0] > 3 && v[0] > 0 && x[2] < PEAK_H && ++below > 60) { if (touched) touched[0] = hits; return -1; }
        for (const p of PANELS) {
            const c = toBall(p, x);
            if (!c) continue;
            const l = Math.sqrt(dot(c, c)) || 1e-6, n = [c[0] / l, c[1] / l, c[2] / l], vn = dot(v, n);
            for (let k = 0; k < 3; k++) x[k] += n[k] * (R - l);
            if (vn >= 0) continue;
            hits++;
            const slow = vn > -15, jn = -(1 + (slow ? 0 : bounce)) * vn;       // slow: it rolls
            const rim = cross(spin, [-R * n[0], -R * n[1], -R * n[2]]);
            const slip = [0, 1, 2].map(k => v[k] - vn * n[k] + rim[k]), s = Math.sqrt(dot(slip, slip));
            const jt = s > 1e-6 ? Math.min(0.4 * s, grip * jn) / s : 0;        // a thin shell: 0.4 stops all of the slip
            const j = [-slip[0] * jt, -slip[1] * jt, -slip[2] * jt], w = cross([-R * n[0], -R * n[1], -R * n[2]], j);
            for (let k = 0; k < 3; k++) { v[k] += jn * n[k] + j[k]; spin[k] += w[k] / (2 / 3 * R * R); }
        }
        // resting inside: too slow to climb out over the lip again
        if (x[0] < -R && x[2] > 0 && dot(v, v) / 2 < G * S30 * -x[0] && i > 20 && hits) { if (touched) touched[0] = hits; return 0; }
    }
    if (touched) touched[0] = hits;
    return x[0] < 0 && x[2] > 0 ? 0 : -1;
}

/** The sharp edge: inside the opening's outline with this much room (in) round the pollen's centre. */
function insideOutline(s, w, room) {
    if (w < room || Math.abs(s) > HALF_W - room) return false;
    const slope = (PEAK_H - WALL_H) / HALF_W;
    return w < PEAK_H - slope * Math.abs(s) - room * Math.hypot(1, slope);
}

module.exports = { follow, insideOutline, R, DEPTH, HALF_W, WALL_H, PEAK_H };

if (require.main === module) {
    const t0 = Date.now();
    // Our shot at the opening: 93 in/s, along the cell's floor, topspin (it turns about -s). Every point of the opening:
    const show = (name, side, speed, bounce, grip) => {
        const a = side * Math.PI / 180, dir = [-Math.cos(a), Math.sin(a), 0.08], n = [0, 0, 0, 0];
        const rows = [];
        for (let w = 14; w >= -1.5; w -= 0.5) {
            let row = w.toFixed(1).padStart(5) + ' ';
            for (let s = -11; s <= 11; s += 0.5) {
                const back = 3 / -dir[0];
                const r = follow([3, s - dir[1] * back, w - dir[2] * back], dir.map(d => d * speed), [-52 * Math.sin(a), -52 * Math.cos(a), 0], bounce, grip);
                const k = (r === 0 ? 0 : 2) + (insideOutline(s, w, R) ? 0 : 1);
                n[k]++;
                row += '#o x.'[k === 3 ? 4 : k === 2 ? 3 : k];
            }
            rows.push(row);
        }
        console.log(`${name}, bounce ${bounce}, grip ${grip}: clean in ${n[0]}, in off an edge ${n[1]}, clean but out again ${n[2]}`);
        if (grip === 0.25) rows.forEach(r => console.log(r));
    };
    console.log('# clean in   o in off an edge or wall   x crosses clean, hops out again   . out');
    for (const side of [0, 45]) for (const bounce of [0.35, 0.5, 0.65]) for (const grip of [0.1, 0.25, 0.4]) if (grip === 0.25 || bounce === 0.5) show(side ? '45 deg from the side' : 'straight on', side, 93, bounce, grip);
    console.log(((Date.now() - t0) / 1000).toFixed(1), 's');
}
