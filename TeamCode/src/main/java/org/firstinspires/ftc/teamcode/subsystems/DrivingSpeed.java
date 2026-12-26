package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.tuning.SafeFile;
import org.firstinspires.ftc.teamcode.tuning.ShooterGainStore;
import org.firstinspires.ftc.teamcode.tuning.ShotWindow;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * What the reports of bursts shot WHILE DRIVING taught (team, 25 Dec 2026: "the walking shot maybe need a special learning, it cannot
 * be used as same"). Until then such a report taught nothing. Now it teaches only this, and standing bursts never do: neither can
 * spoil the other.
 *
 *   speed while driving = standing there (window + DistanceSpeed) + calculated (DrivingShot) + rpm(range, to)
 *   rpm(range, to)      = ALWAYS + ALONG x to / SHOT_WALK_MAX_IPS
 *
 *  - ALWAYS: whatever way it drives. The drive takes battery from the shooter, the pollen shake in the supply.
 *  - ALONG: driving at the hive (to > 0) one way, driving away as much the other way: what the calculation gets wrong.
 * Two numbers, because reports are few. Each is the most likely one (Bayes, like DistanceSpeed): how well it explains the reports from
 * about that far away (REACH_IN), against UNSURE. Standing it is 0, and it comes in with the speed like the rest of DrivingShot.
 * Every pollen counts with the place and the speed the robot had when it left.
 * Saved in FIRST/settings/33541_shot_driving.txt. Nothing is learned without a report.
 */
public class DrivingSpeed {

    public static final String FILE_NAME = "33541_shot_driving.txt";
    private static final double NODE_R0 = 26, NODE_STEP = 10, REACH_IN = 12;
    private static final int NODES = 5;                  // 26-66 in
    /**
     * How far off the calculation may be (rpm, one sigma): always, and driving at the hive at SHOT_WALK_MAX_IPS.
     * Trained before the first report (26 Dec 2026, tools/physim/pretrain_walk.cjs; simulated). 1000 drives by chance found nothing to add to the
     * calculation itself (less than 0.1 % more bursts with all 4 in), so it starts at 0. But of all launches that fit the team's reports, each by itself
     * is off by only 5-50 always and 25-80 along. It was 120 and 150: on pretend robots whose calculation is right, 20
     * reports then cost 7 of 79 % of the bursts, now 5; if it is off by about 60 and 80, 71 % instead of 70 % go in then; far off (150, 200),
     * it needs a few reports more (after 4: 57 instead of 61 %).
     */
    private static final double UNSURE_ALWAYS = 80, UNSURE_ALONG = 130;
    private static final double MOST = 400, STEP = 25;
    private static final int MAX_SHOTS = 80;             // pollen: 20 bursts
    /** A pollen left while driving from this speed on (in/s, as DrivingShot counts it). */
    private static final double DRIVES_IPS = 3;

    private static final class Shot {
        final double range, bearing, to, left, exit;
        final int status, pos;
        final double counts;
        Shot(double range, double bearing, double to, double left, int status, double exit, int pos, double counts) {
            this.range = range; this.bearing = bearing; this.to = to; this.left = left; this.status = status; this.exit = exit; this.pos = pos; this.counts = counts;
        }
    }

    private final List<Shot> shots = new ArrayList<>();
    /** {always, along} at every node. Never changed, only replaced (fit): the drive loop reads it. */
    private double[][] learned = new double[NODES][2];

    /** Did it drive when this pollen left? Speed at the hive and sideways (in/s), as DrivingShot counts them. */
    public static boolean drove(double to, double left) { return Math.hypot(to, left) >= DRIVES_IPS; }

    /** How much of ALWAYS counts: nothing standing, all of it from SHOT_LEAD_FROM_IPS x 2 on. */
    private static double drives(double to, double left) { return Math.min(1, Math.hypot(to, left) / (2 * Math.max(0.5, SHOT_LEAD_FROM_IPS))); }
    private static double along(double to) { return Math.max(-2, Math.min(2, to / Math.max(1, SHOT_WALK_MAX_IPS))); }

    /** Rpm to add from this far away at this speed (DrivingShot.to, left). */
    public double rpm(double range, double to, double left) {
        if (Double.isNaN(range) || to == 0 && left == 0) return 0;
        double r = Math.max(0, Math.min(NODES - 1, (range - NODE_R0) / NODE_STEP));
        int i = Math.min((int) r, NODES - 2);
        double u = r - i, always = (1 - u) * learned[i][0] + u * learned[i + 1][0], along = (1 - u) * learned[i][1] + u * learned[i + 1][1];
        return always * drives(to, left) + along * along(to);
    }

    /** One report: per pollen where it left {range, bearing, to, left}, how it landed, its speed (NaN: not known). Returns how many count. */
    public int learn(double[][] spots, int[] codes, double[] exits) {
        int n = 0;
        for (int k = 0; k < codes.length; k++) {
            if (codes[k] != ShotWindow.IN && codes[k] != ShotWindow.LOW && codes[k] != ShotWindow.HIGH || spots[k] == null) continue;
            double[] p = spots[k];
            if (Double.isNaN(exits[k] + p[0] + p[1] + p[2] + p[3]) || !drove(p[2], p[3]) || !DistanceSpeed.canScore(p[0], p[1])) continue;
            shots.add(new Shot(p[0], p[1], p[2], p[3], codes[k], exits[k], k, 1));
            n++;
        }
        while (shots.size() > MAX_SHOTS) shots.remove(0);
        return n;
    }

    /** The shot itself changed (a new grip layer; ShotWindow.changed: this sure): the older reports count less. */
    public void fade(double changed) {
        if (changed <= 0) return;
        for (int i = 0; i < shots.size(); i++) {
            Shot o = shots.get(i);
            shots.set(i, new Shot(o.range, o.bearing, o.to, o.left, o.status, o.exit, o.pos, o.counts * (1 - FADES * changed)));
        }
    }

    public DrivingSpeed copy() {
        DrivingSpeed d = new DrivingSpeed();
        d.shots.addAll(shots);
        d.learned = learned;
        return d;
    }

    /** The drive loop takes over what the learner worked out. */
    public void take(DrivingSpeed learner) { learned = learner.learned; }

    public int count() { return shots.size(); }

    /** Works both numbers out again, on top of what is right standing (window A, places). Slow: not in the drive loop. */
    public void fit(ShotWindow window, DistanceSpeed places) {
        double[][] next = new double[NODES][2];
        if (!shots.isEmpty()) {
            int far = (int) Math.ceil(3 * MOST / STEP), n = 2 * far + 1, half = (int) (MOST / STEP);
            double[][] says = new double[shots.size()][n];   // ln(chance of that report) for every correction
            for (int s = 0; s < says.length; s++) {
                Shot o = shots.get(s);
                double wall = o.exit - places.rpm(o.range, o.bearing) - DrivingShot.rpm(o.range, o.to), narrower = places.narrower(o.range, o.bearing);
                for (int d = 0; d < n; d++) says[s][d] = Math.log(window.chance("A", o.status, wall - (d - far) * STEP, o.pos, narrower));
            }
            for (int i = 0; i < NODES; i++) next[i] = likely(NODE_R0 + i * NODE_STEP, says, far, half);
        }
        learned = next;
    }

    /** The mean of both over everything they may be. */
    private double[] likely(double range, double[][] says, int far, int half) {
        int n = 2 * half + 1;
        double[][] ln = new double[n][n];
        double top = -Double.MAX_VALUE;
        for (int a = 0; a < n; a++) for (int b = 0; b < n; b++) {
            double always = (a - half) * STEP / UNSURE_ALWAYS, along = (b - half) * STEP / UNSURE_ALONG;
            ln[a][b] = -(always * always + along * along) / 2;
        }
        for (int s = 0; s < says.length; s++) {
            Shot o = shots.get(s);
            double in = (o.range - range) / REACH_IN, w = o.counts * Math.exp(-in * in / 2), drives = drives(o.to, o.left), along = along(o.to);
            if (w < 0.02) continue;
            for (int a = 0; a < n; a++) for (int b = 0; b < n; b++) {
                double at = far + (a - half) * drives + (b - half) * along;
                int k = Math.max(0, Math.min(2 * far - 1, (int) at));
                double u = Math.max(0, Math.min(1, at - k));
                ln[a][b] += w * ((1 - u) * says[s][k] + u * says[s][k + 1]);
            }
        }
        for (double[] row : ln) for (double v : row) top = Math.max(top, v);
        double sum = 0, always = 0, along = 0;
        for (int a = 0; a < n; a++) for (int b = 0; b < n; b++) {
            double p = Math.exp(ln[a][b] - top);
            sum += p;
            always += p * (a - half) * STEP;
            along += p * (b - half) * STEP;
        }
        return new double[]{always / sum, along / sum};
    }

    /** For the Driver Station: what it adds from here, sideways and at the hive. */
    public String describe(double range) {
        return shots.isEmpty() ? "no report of a burst shot while driving yet: calculated only"
                : String.format(Locale.US, "%d reported pollen: %+.0f rpm sideways, %+.0f at the hive, %+.0f away from it (at %.0f in/s)", shots.size(),
                rpm(range, 0, SHOT_WALK_MAX_IPS), rpm(range, SHOT_WALK_MAX_IPS, 0), rpm(range, -SHOT_WALK_MAX_IPS, 0), SHOT_WALK_MAX_IPS);
    }

    // ------------------------------------------------------------------ the file

    /** One line of the file: a reported pollen. Anything else, or a broken line, is left out. */
    void read(String line) {
        String[] p = line.trim().split("\\s+");
        if (p.length != 9 || !p[0].equals("drive")) return;
        try {
            int status = p[5].equals("IN") ? ShotWindow.IN : p[5].equals("LOW") ? ShotWindow.LOW : p[5].equals("HIGH") ? ShotWindow.HIGH : 99;
            double[] v = new double[p.length];
            for (int i = 1; i < p.length; i++) if (i != 5) v[i] = Double.parseDouble(p[i]);
            int pos = (int) v[7];
            double sum = 0;
            for (double x : v) sum += x;
            if (status != 99 && pos >= 0 && pos < 4 && !Double.isNaN(sum) && !Double.isInfinite(sum))
                shots.add(new Shot(v[1], v[2], v[3], v[4], status, v[6], pos, Math.max(0, Math.min(1, v[8]))));
        } catch (NumberFormatException ignored) {
            // skip a broken line
        }
    }

    String text() {
        StringBuilder sb = new StringBuilder("# reported pollen shot while driving: range (in), bearing (deg), speed at the hive, to the left (in/s), landed, its speed (rpm), pollen 0-3, how much it still counts\n");
        for (Shot o : shots)
            sb.append(String.format(Locale.US, "drive %.1f %.0f %.1f %.1f %s %.0f %d %.3f\n", o.range, o.bearing, o.to, o.left,
                    o.status == ShotWindow.IN ? "IN" : o.status == ShotWindow.LOW ? "LOW" : "HIGH", o.exit, o.pos, o.counts));
        return sb.toString();
    }

    private static File file() { return SafeFile.settings(FILE_NAME); }

    public void load() {
        if (!ShooterGainStore.persist) return;
        try {
            for (String line : SafeFile.read(file()).split("\n")) read(line);
        } catch (IOException | RuntimeException ignored) {
            // corrupt file: what was read, or the calculation alone
        }
    }

    /** Beside the drive loop: a slow write must not hold it up. */
    public void save() {
        if (!ShooterGainStore.persist || shots.isEmpty() && !file().exists()) return;
        try {
            SafeFile.write(file(), text());
        } catch (IOException | RuntimeException ignored) {
            // can't save: keep going, the old file stays
        }
    }
}
