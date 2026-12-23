// Tests the part of replay33541.html that reads the logs:  node tools/replay/test_replay.cjs [folder with real logs]
"use strict";
const fs = require("fs"), path = require("path"), assert = require("assert");
const html = fs.readFileSync(path.join(__dirname, "replay33541.html"), "utf8");
const core = /<script id="core">([\s\S]*?)<\/script>/.exec(html)[1];
const R = new Function(core + "\nreturn { parseLog, rowAt, placeOnField, findBursts, findProblems, addWorkedOut, summary, clock, nameOf, stretches };")();

/** A made-up run: 50 loops a second, row(t) gives what differs from standing still. */
function make(seconds, row, names = "t,stage,power,volts,rpm,target,feeding,burst,hits,exit,aim,x,y,heading,vx,vy,supply_rpm,supply_power,balls") {
  const cols = names.split(","), lines = [names];
  for (let k = 0; k < seconds * 50; k++) {
    const t = k / 50, v = { t: t.toFixed(4), stage: "TELEOP", volts: 12.8, exit: "NaN", aim: "NaN", ...row(t) };
    lines.push(cols.map(c => v[c] ?? 0).join(","));
  }
  return lines.join("\n") + "\n";
}
const read = csv => { const log = R.parseLog(csv); R.addWorkedOut(log); return log; };
const tests = {
  "columns by name, cut lines left out"() {
    const log = R.parseLog("t,rpm,stage\r\n0.02,100,TELEOP\r\n0.04,NaN,TELEOP\r\n0.06,3\r\n");
    assert.equal(log.n, 2);
    assert.equal(log.bad, 1);
    assert.equal(log.num.rpm[0], 100);
    assert(Number.isNaN(log.num.rpm[1]));
    assert.equal(log.text.stage[1], "TELEOP");
    assert.equal(R.parseLog("").n, 0);
    assert.equal(R.parseLog("ticks,volts\n1,2\n").n, 0);
  },
  "the row at a time"() {
    const t = [0, 1, 2, 4];
    assert.deepEqual([-1, 0, 0.9, 1, 3.9, 4, 99].map(x => R.rowAt(t, x)), [0, 0, 0, 1, 2, 3, 3]);
  },
  "a burst with its shots and its report"() {
    const log = read(make(6, t => t < 1 || t > 3 ? (t >= 4 && t < 4.019 ? { stage: "REPORT_burst7_IN/IN/LOW/---" } : {}) : {
      burst: 7, feeding: t > 1.5 ? 1 : 0, aim: 4300, hits: t < 2 ? 0 : t < 2.2 ? 1 : 2, exit: t < 2 ? NaN : t < 2.2 ? 4310 : 4280, volts: 11.5 }));
    const [b, ...more] = R.findBursts(log);
    assert.equal(more.length, 0);
    assert.equal(b.hits, 2);
    assert.deepEqual(b.shots.map(s => [s.t, s.exit, s.aim]), [[2, 4310, 4300], [2.2, 4280, 4300]]);
    assert(Math.abs(b.fed - 1.52) < 0.021);
    assert.deepEqual(b.report.says, ["IN", "IN", "LOW", "---"]);
    const s = R.summary(log, [b]);
    assert.deepEqual([s.shot, s.reported, s.inside, s.low], [2, 3, 2, 11.5]);
    assert(Math.abs(s.loop - 20) < 0.01);
  },
  "let go and pulled again is another try"() {
    const log = read(make(8, t => t >= 1 && t < 2 ? { burst: 3 } : t >= 4 && t < 5 ? { burst: 3, hits: t < 4.5 ? 0 : 1, exit: 4300 } : t >= 6 && t < 6.019 ? { stage: "REPORT_burst3_LOW/---/---/---" } : {}));
    const b = R.findBursts(log);
    assert.deepEqual(b.map(x => [x.no, x.hits, x.report && x.report.says[0]]), [[3, 0, null], [3, 1, "LOW"]]);
    assert.equal(R.summary(log, b).bursts, 1);
  },
  "faults"() {
    const say = row => R.findProblems(read(make(10, row))).map(p => p.what);
    assert.deepEqual(say(() => ({})), []);
    assert.match(say(t => t > 2 && t < 3.5 ? { power: 1 } : {}).join(), /^Flywheel at full power but 0 rpm for 1\.5 s/);
    assert.deepEqual(say(t => t > 2 && t < 2.4 ? { power: 1 } : {}), [], "it only starts");
    assert.match(say(t => t > 2 && t < 4 ? { supply_power: 1 } : {}).join(), /^Supply at full power but it stood still for 2\.0 s|^Supply at full power but it stood still for 1\.9 s/);
    assert.deepEqual(say(t => t > 2 && t < 4 ? { supply_power: 1, balls: 4 } : {}), [], "full, the gate closed: no fault");
    assert.equal(say(t => t > 2 && t < 4 && Math.floor(t * 10) % 2 ? { volts: 9.2 } : {}).join(), "Battery down to 9.2 V", "one dip after another is said once");
    assert.deepEqual(say(t => ({ x: t > 5 ? 30 : 0 })), ["The position leapt 30 in"]);
    const lines = make(4, () => ({})).split("\n");
    lines.splice(60, 20);
    assert.deepEqual(R.findProblems(read(lines.join("\n"))).map(p => p.what), ["The loop stood still for 0.42 s"]);
  },
  "where it is on the field"() {
    const near = (a, b) => a.forEach((v, i) => assert(Math.abs(v - b[i]) < 0.01, a + " / " + b));
    const old = read("t,x,y,heading\n0,10,5,90\n"), at = R.placeOnField(old, false, "red");
    near([at.x[0], at.y[0], at.h[0]], [54.05, -17.75, 270]);
    assert(at.guessed);
    const blue = R.placeOnField(old, false, "blue");
    near([blue.x[0], blue.y[0], blue.h[0]], [-54.05, 17.75, 90]);
    const cam = read("t,x,y,heading,on_field\n0,10,5,90,0\n1,40,-20,45,1\n"), mixed = R.placeOnField(cam, false, "red");
    near([mixed.x[0], mixed.x[1], mixed.y[1], mixed.h[1]], [54.05, 40, -20, 45]);
    const now = read("t,x,y,heading,on_field,field_x,field_y,field_deg\n0,10,5,90,0,33,-44,12\n"), known = R.placeOnField(now, false, "red");
    near([known.x[0], known.y[0], known.h[0]], [33, -44, 12]);
    assert(!known.guessed);
    const auto = R.placeOnField(read("t,stage,x,y,heading\n0,AUTO,10,5,90\n"), false, "red");
    near([auto.x[0], auto.y[0], auto.h[0]], [10, 5, 90]);
    assert(!auto.guessed, "an auto knows its start");
    assert(!R.placeOnField(old, true, "red").guessed, "an auto's path log is on the field already");
  },
  "times and names"() {
    assert.deepEqual([R.clock(0), R.clock(59.96), R.clock(61.25, 0), R.clock(782.03, 2)], ["0:00.0", "1:00.0", "1:01", "13:02.03"]);
    assert.equal(R.nameOf("33541_shooter_20261223_195258.csv").when, "23 Dec 19:52:58");
    assert.equal(R.nameOf("33541_pollen_20261223_195258.csv"), null);
    assert.equal(R.nameOf("other.csv"), null);
  }
};
let failed = 0;
for (const [name, test] of Object.entries(tests)) try { test(); console.log("ok    " + name); } catch (e) { failed++; console.log("FAIL  " + name + "\n      " + e.message); }

// every real log there is: read it, and it must make sense
if (process.argv[2]) {
  const files = [], look = dir => { for (const f of fs.readdirSync(dir, { withFileTypes: true })) if (f.isDirectory()) look(path.join(dir, f.name)); else if ((R.nameOf(f.name) || {}).kind?.match(/shooter|path/)) files.push(path.join(dir, f.name)); };
  look(process.argv[2]);
  const kinds = {}; let rows = 0, bad = 0, bursts = 0, reports = 0, empty = 0, slowest = 0;
  for (const f of files) {
    const from = Date.now(), log = R.parseLog(fs.readFileSync(f, "utf8"));
    if (!log.n) { empty++; continue; }
    R.addWorkedOut(log);
    const b = R.findBursts(log), at = R.placeOnField(log, f.includes("_path_"), "red");
    for (const p of R.findProblems(log)) { const k = p.what.replace(/[\d.]+ (s|V|in)\b.*/, "..."); kinds[k] = (kinds[k] || 0) + 1; }
    for (const x of b) { assert(x.to >= x.from && x.hits >= x.shots.length, f); if (x.report) reports++; }
    assert.equal(at.x.length, log.n);
    rows += log.n; bad += log.bad; bursts += b.length;
    slowest = Math.max(slowest, Date.now() - from);
  }
  console.log(`${files.length} real logs: ${rows} rows, ${bad} cut lines, ${empty} empty, ${bursts} bursts, ${reports} reported, slowest ${slowest} ms`);
  console.log(kinds);
}
process.exit(failed ? 1 : 0);
