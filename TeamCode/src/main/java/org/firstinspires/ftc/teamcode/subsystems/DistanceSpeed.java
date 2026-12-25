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
 * How much faster (+) or slower (-) the flywheel must turn from a spot than with the robot's back
 * against the wall, straight at the hive. The scoring window (ShotWindow) was learned there, so at
 * the wall this is 0 and the burst is the tuned one.
 *
 *   rpm(range, bearing) = the simulated table (SimShotDatabase.LOWEST, HIGHEST) + what the reports taught
 *
 * LEARNING (23 Dec 2026): every gamepad 2 report is kept with the place it was shot from and the speed each pollen really left
 * with. For every place (4 in x 15 deg) the learned part is the most likely correction (Bayes): how well it explains the
 * reports from around there (REACH_IN, REACH_DEG), against how sure the table is there
 * (SimShotDatabase.UNSURE: good at 48 in, a guess closer than 30 in). So a few LOW move a place much where the table is a guess
 * and little where it is good, an IN says "right as it is", and one odd pollen can't throw it off. A report never moves another
 * place more than its own (LIMIT). Left and right of the
 * cell are the same shot. A place never moves the wall's speeds; near the wall the report teaches the scoring window too
 * (wallShare), because what changed there (a new grip layer) changed the shot everywhere.
 * Saved in FIRST/settings/ (FILE_NAME); until there is a file, START_REPORTS count. Nothing is learned without a report.
 *
 * Range (in) from the robot centre to the middle of the raised cell's opening; bearing (deg) from
 * the way the opening faces.
 */
public class DistanceSpeed {

    public static final String FILE_NAME = "33541_shot_places_dec25b.txt";
    private static final double NODE_R0 = 24, NODE_STEP = 4, NODE_DEG = 15;
    private static final int NODES = 13, ANGLES = 5;     // 24-72 in, 0-60 deg to either side
    private static final double REACH_IN = 6, REACH_DEG = 25;
    /** How far off the table may be: this many times what its fitted shots disagree on, and this much (rpm) besides, away from
     *  the wall. Tuned in the simulator (tables 100-250 rpm off): 80 rpm learns the far shot (60 in) slower than a plain step
     *  of 120 did, 220 rpm is no better than 160. */
    private static final double UNSURE_TIMES = 2, UNSURE_RPM = 160;
    private static final double MAX_LEARNED = 600, STEP = 20;
    /**
     * No place moves further than the reports moved their own place, and less with the distance: near() to the power of LIMIT, from
     * LIMIT_FULL on all of it (4 in away 89 %, 8 in 23 %). Before 25 Dec three bursts from 36 in, all HIGH, moved 28 in more than
     * 36 in, because the table is less sure there. Simulated with such wrong reports: 28 in keeps 92 % of the pollen in (it was 1 %,
     * with LIMIT 1 51 %); with honest reports 0, 0.5, 1 and 2 all learn as well as no limit (within 0.2 %).
     */
    private static final double LIMIT = 2, LIMIT_FULL = 0.72;
    /** What its own place is: only reports this many times closer than REACH_IN and REACH_DEG count for it. */
    private static final double OWN = 2;
    private static final int MAX_SHOTS = 160;            // pollen: ~40 bursts
    /** From this share on a report teaches the scoring window too. */
    private static final double WINDOW_SHARE = 0.5;

    /** One reported pollen: from where, IN / LOW / HIGH, its speed less what the table adds there, pollen 0-3. */
    private static final class Shot {
        final double range, bearing, rpm;
        final int status, pos;
        final double counts;                             // less than 1: the shot has changed since (faded)
        Shot(double range, double bearing, int status, double rpm, int pos, double counts) {
            this.range = range; this.bearing = Math.abs(bearing); this.status = status; this.rpm = rpm; this.pos = pos; this.counts = counts;
        }
    }

    private final List<Shot> shots = new ArrayList<>();
    /** The reports' part at every node. Never changed, only replaced (fit): the drive loop reads it. */
    private double[][] learned = new double[NODES][ANGLES];

    /** How much a shot from here is like one from the wall (1), where the scoring window was learned. */
    private static double like(double range, double bearing) {
        return near(range - SimShotDatabase.WALL_RANGE_IN, bearing);
    }

    private static double near(double in, double deg) {
        return Math.exp(-(in * in / (REACH_IN * REACH_IN) + deg * deg / (REACH_DEG * REACH_DEG)) / 2);
    }

    /** How much a report from here counts for the scoring window: 1 at the wall, 0 where it is another shot (or an unknown place). */
    public static double wallShare(double range, double bearing) {
        double w = Double.isNaN(range + bearing) ? 0 : like(range, bearing);
        return w >= WINDOW_SHARE ? w : 0;
    }

    /** Could a burst go in from here at all? If not, the position is wrong and a report says nothing about the place. */
    public static boolean canScore(double range, double bearing) { return inFront(range, bearing) >= 0.5; }

    /**
     * Rpm to add to the wall's speeds here: how far the middle of the window that scores has moved, plus what the reports
     * taught. It fades out to 0 where nothing goes in: beside or behind the cell (70 to 80 deg), under it (26 to 18 in) and far
     * away (66 to 74 in). The flywheel then doesn't race while driving there, and when the robot thinks it shoots from there,
     * its position is wrong (23 Dec: INIT in the middle of the field) and the wall's speeds are the better guess.
     */
    public double rpm(double range, double bearing) {
        double f = inFront(range, bearing);
        return f <= 0 ? 0 : f * (tableRpm(range, bearing) + learned(range, bearing));
    }

    /** What the table alone adds here. */
    private static double added(double range, double bearing) { return inFront(range, bearing) * tableRpm(range, bearing); }

    private static double tableRpm(double range, double bearing) {
        return (table(SimShotDatabase.LOWEST, range, bearing) + table(SimShotDatabase.HIGHEST, range, bearing)) / 2;
    }

    /**
     * How much farther in than at the wall each edge of that window is (rpm). The opening is a house with a sloped roof: from
     * the side it looks narrower and its roof comes down. Closer in the table says it is wider (50 to 70 rpm each edge at 30 in), but the
     * team's 199 reported pollen of 24 and 25 Dec don't: "as wide as at the wall" foretells them better (by 3 to 4 in ln). So never less than 0.
     */
    public double narrower(double range, double bearing) {
        double f = inFront(range, bearing);
        return f <= 0 ? 0 : Math.max(0, f * (table(SimShotDatabase.LOWEST, range, bearing) - table(SimShotDatabase.HIGHEST, range, bearing)) / 2);
    }

    private static double inFront(double range, double bearing) {
        return Double.isNaN(range + bearing) ? 0 : clamp((80 - Math.abs(bearing)) / 10, 1) * clamp((range - 18) / 8, 1) * clamp((74 - range) / 8, 1);
    }

    private static double table(short[][] t, double range, double bearing) {
        double r = clamp((range - SimShotDatabase.SPEED_R0) / SimShotDatabase.SPEED_R_STEP, t.length - 1);
        double b = clamp((bearing - SimShotDatabase.SPEED_B0) / SimShotDatabase.SPEED_B_STEP, t[0].length - 1);
        int i = Math.min((int) r, t.length - 2), j = Math.min((int) b, t[0].length - 2);
        double u = r - i, v = b - j;
        return (1 - u) * ((1 - v) * t[i][j] + v * t[i][j + 1]) + u * ((1 - v) * t[i + 1][j] + v * t[i + 1][j + 1]);
    }

    /** The reports' part here. */
    double learned(double range, double bearing) {
        double r = clamp((range - NODE_R0) / NODE_STEP, NODES - 1), b = clamp(Math.abs(bearing) / NODE_DEG, ANGLES - 1);
        int i = Math.min((int) r, NODES - 2), j = Math.min((int) b, ANGLES - 2);
        double u = r - i, v = b - j;
        double[] near = learned[i], far = learned[i + 1];
        return (1 - u) * ((1 - v) * near[j] + v * near[j + 1]) + u * ((1 - v) * far[j] + v * far[j + 1]);
    }

    /** One report of a burst shot from here: IN / LOW / HIGH and the speed per pollen (NaN: not known), 0-3 = its place in the burst. */
    public void learn(double range, double bearing, int[] codes, double[] exits) {
        for (int k = 0; k < codes.length; k++) {
            if (codes[k] != ShotWindow.IN && codes[k] != ShotWindow.LOW && codes[k] != ShotWindow.HIGH || Double.isNaN(exits[k])) continue;
            shots.add(new Shot(range, bearing, codes[k], exits[k] - added(range, bearing), k, 1));
        }
        while (shots.size() > MAX_SHOTS) shots.remove(0);
    }

    /**
     * The shot changed (ShotWindow.changed: this sure) before a burst from here: the older reports from around here count less,
     * and as much of all the others as a shot from here is like one from the wall (share), where it changed for all.
     */
    public void fade(double range, double bearing, double share, double changed) {
        for (int i = 0; i < shots.size(); i++) {
            Shot o = shots.get(i);
            double here = Math.max(share, near(o.range - range, o.bearing - Math.abs(bearing)));
            shots.set(i, new Shot(o.range, o.bearing, o.status, o.rpm, o.pos, o.counts * (1 - FADES * changed * here)));
        }
    }

    /** The same reports and corrections, to learn on beside the drive loop. */
    public DistanceSpeed copy() {
        DistanceSpeed d = new DistanceSpeed();
        d.shots.addAll(shots);
        d.learned = learned;
        return d;
    }

    /** The drive loop takes over what the learner worked out. */
    public void take(DistanceSpeed learner) { learned = learner.learned; }

    /** Works out every place's correction again, against this scoring window (A). Slow: not in the drive loop. */
    public void fit(ShotWindow window) {
        int half = (int) (MAX_LEARNED / STEP), n = 2 * half + 1;
        double[][] says = new double[shots.size()][];    // ln(chance of that report) for every correction
        for (int s = 0; s < says.length; s++) {
            Shot o = shots.get(s);
            double narrower = narrower(o.range, o.bearing);
            says[s] = new double[n];
            for (int d = 0; d < n; d++) says[s][d] = Math.log(window.chance("A", o.status, o.rpm - (d - half) * STEP, o.pos, narrower));
        }
        double[] own = new double[shots.size()];         // how far the reports from its own place move that place
        for (int s = 0; s < own.length; s++) own[s] = s > 0 && samePlace(shots.get(s), shots.get(s - 1)) ? own[s - 1]
                : ownMove(shots.get(s).range, shots.get(s).bearing, says);
        double[][] next = new double[NODES][ANGLES];
        for (int i = 0; i < NODES; i++) for (int j = 0; j < ANGLES; j++) {
            double range = NODE_R0 + i * NODE_STEP, bearing = j * NODE_DEG, up = 0, down = 0;
            for (int s = 0; s < own.length; s++) {
                double most = own[s] * Math.min(1, Math.pow(near(shots.get(s).range - range, shots.get(s).bearing - bearing), LIMIT) / LIMIT_FULL);
                up = Math.max(up, most);
                down = Math.min(down, most);
            }
            next[i][j] = Math.max(down, Math.min(up, likely(range, bearing, says, 1)));
        }
        learned = next;
    }

    private static boolean samePlace(Shot a, Shot b) { return a.range == b.range && a.bearing == b.bearing; }

    /** How far this place moves by its own reports, as far as those from around it agree. */
    private double ownMove(double range, double bearing, double[][] says) {
        double self = likely(range, bearing, says, OWN), all = likely(range, bearing, says, 1);
        return self * all <= 0 ? 0 : Math.abs(self) < Math.abs(all) ? self : all;
    }

    /** The most likely correction here (its mean), by all reports from around here; closer = 2: from half as far around. */
    private double likely(double range, double bearing, double[][] says, double closer) {
        int half = (int) (MAX_LEARNED / STEP), n = 2 * half + 1;
        double unsure = unsure(range, bearing);
        double[] ln = new double[n];
        for (int d = 0; d < n; d++) ln[d] = -(d - half) * STEP * (d - half) * STEP / (2 * unsure * unsure);
        for (int s = 0; s < says.length; s++) {
            double w = near(closer * (shots.get(s).range - range), closer * (shots.get(s).bearing - bearing));
            if (w < 0.02) continue;
            for (int d = 0; d < n; d++) ln[d] += w * shots.get(s).counts * says[s][d];
        }
        double top = -Double.MAX_VALUE, sum = 0, mean = 0;
        for (double v : ln) top = Math.max(top, v);
        for (int d = 0; d < n; d++) {
            double p = Math.exp(ln[d] - top);
            sum += p;
            mean += p * (d - half) * STEP;
        }
        return mean / sum;
    }

    /** How far the table may be off here (rpm, one sigma): next to nothing where the scoring window was learned. */
    private static double unsure(double range, double bearing) {
        double r = clamp((range - SimShotDatabase.SPEED_R0) / SimShotDatabase.SPEED_R_STEP, SimShotDatabase.UNSURE.length - 1);
        int i = Math.min((int) r, SimShotDatabase.UNSURE.length - 2);
        double shots = SimShotDatabase.UNSURE[i] + (r - i) * (SimShotDatabase.UNSURE[i + 1] - SimShotDatabase.UNSURE[i]);
        double like = like(range, bearing);
        return Math.max(1, Math.hypot(UNSURE_TIMES * shots, UNSURE_RPM) * Math.sqrt(1 - like * like));
    }

    private static double clamp(double v, double max) {
        return Math.max(0, Math.min(max, v));
    }

    // ------------------------------------------------------------------ the file

    /**
     * Until 25 Dec 2026 the file held each speed less what the table of then added ("shot" lines), and that table was wrong close in: it
     * thought of a flatter shot and added up to 300 rpm where 150 less are needed. This is what it added straight on, from 26 in every
     * 2 in. Now the file holds the real speeds ("exit" lines), so another table can use them too.
     */
    private static final double[] ADDED_BEFORE = {412, 300, 154, 44, -20, -56, -72, -72, -65, -54, -32, -4, 27, 60, 98, 142, 186, 234};

    private static double addedBefore(double range, double bearing) {
        double r = clamp((range - 26) / 2, ADDED_BEFORE.length - 1);
        int i = Math.min((int) r, ADDED_BEFORE.length - 2);
        return inFront(range, bearing) * (ADDED_BEFORE[i] + (r - i) * (ADDED_BEFORE[i + 1] - ADDED_BEFORE[i]));
    }

    /** One line of the file: a reported pollen. Anything else, or a broken line, is left out. */
    void read(String line) {
        String[] p = line.trim().split("\\s+");
        if (p.length != 7 || !p[0].equals("exit") && !p[0].equals("shot")) return;
        try {
            int status = p[3].equals("IN") ? ShotWindow.IN : p[3].equals("LOW") ? ShotWindow.LOW : p[3].equals("HIGH") ? ShotWindow.HIGH : 99;
            int pos = Integer.parseInt(p[5]);
            double range = Double.parseDouble(p[1]), bearing = Double.parseDouble(p[2]), rpm = Double.parseDouble(p[4]), counts = clamp(Double.parseDouble(p[6]), 1);
            if (p[0].equals("shot")) rpm += addedBefore(range, bearing);
            if (status != 99 && pos >= 0 && pos < 4 && !Double.isNaN(range + bearing + rpm + counts))
                shots.add(new Shot(range, bearing, status, rpm - added(range, bearing), pos, counts));
        } catch (NumberFormatException ignored) {
            // skip a broken line
        }
    }

    /** The file's text: every reported pollen with the speed it really left with. */
    String text() {
        StringBuilder sb = new StringBuilder("# reported pollen: range (in), bearing (deg), landed, its speed (rpm), pollen 0-3, how much it still counts\n");
        for (Shot o : shots)
            sb.append(String.format(Locale.US, "exit %.1f %.0f %s %.0f %d %.3f\n", o.range, o.bearing,
                    o.status == ShotWindow.IN ? "IN" : o.status == ShotWindow.LOW ? "LOW" : "HIGH", o.rpm + added(o.range, o.bearing), o.pos, o.counts));
        return sb.toString();
    }

    /**
     * The team's reports of 25 Dec 2026 from places off the wall, "38.2,12,0.69:4237I0,4325L1" = 38.2 in, 12 deg, how much they still count: pollen
     * 1 at 4237 rpm IN, pollen 2 at 4325 LOW. From the logs, with 2.5 in more than the robot wrote down then: its camera error was that much off
     * (LL_LEARN_SHARE). The old file (33541_shot_places.txt) has the wrong distances and stays on the hub unused.
     */
    static final String START_REPORTS = ""
            + "48.9,17,0.42:4237I0,4325L1,4329L2,4407L3 48.2,13,0.49:4176L0,4255L1,4192H2,4223H3 48.2,15,0.51:4180I0,4249I1,4215I2,4200I3 "
            + "42.4,8,0.45:4178I0,4175I1,4169I2,4198L3 52.0,14,0.67:4319I0,4305I1,4317I2,4255I3 29.1,6,0.52:4249H0,4248I1,4256H2,4243I3 "
            + "34.8,14,0.46:4072H0,3969I1,4054I2,3890L3 44.2,7,0.52:4159I0,4188I1,4169I2,4025L3 45.3,3,0.56:4213I0,4197I1,4184I2,4235I3 "
            + "39.8,3,0.50:4123I0,4129I1,4112L2,4164L3 40.0,2,0.52:4128I0,4129I1,4095I2,4110I3 42.2,2,0.56:4158I0,4179L1,4122I2,4118I3 "
            + "29.7,8,0.61:4189H0,4265H1,4245L2,4268L3 39.0,11,0.62:4118I0,4117L1,4125I2,4147I3 45.4,3,0.71:4243I0,4254I1,4240I2,4228I3 "
            + "32.4,13,0.72:4020L0,4051L1,3661L2,4024L3 39.9,19,0.70:4128L0,4146I1,4132I2,4166I3 44.2,18,0.75:4205H0,4222I1,4225I2,4235L3 "
            + "35.2,5,0.74:4114I0,4101I1,4106H2,4062I3 43.4,1,0.76:4203I0,4206I1,4182I2,4186I3 40.4,10,0.78:4148I0,4156I1,4153I2,4165I3 "
            + "42.8,9,0.82:4170I0,4176L1,4176I2,4160L3 42.8,5,0.85:4175I0,4198I1,4193I2,4196L3 36.9,9,0.85:4079I0,4135I1,4117I2,4137I3 "
            + "31.4,14,0.91:4084I0,4119I1,4124I2,4115H3 44.1,18,0.91:4216I0,4219L1,4203I2,4221I3 41.3,8,0.92:4174I0,4178L1,4173I2,4169I3 "
            + "39.8,3,0.94:4147L0,4158I1,4170I2,4167I3 36.0,8,0.97:4095I0,4125I1,4124I2,4124L3 50.0,9,1.00:4242I0,4274L1,4119I2,4133L3 ";

    /** There is no file yet, or an empty one: the reports so far. */
    void start() {
        for (String burst : START_REPORTS.trim().split("\\s+")) {
            String[] p = burst.split("[,:]");
            for (int i = 3; i < p.length; i++) {
                int n = p[i].length();
                char s = p[i].charAt(n - 2);
                read("exit " + p[0] + " " + p[1] + (s == 'I' ? " IN " : s == 'L' ? " LOW " : " HIGH ") + p[i].substring(0, n - 2) + " " + p[i].charAt(n - 1) + " " + p[2]);
            }
        }
    }

    private static File file() {
        return SafeFile.settings(FILE_NAME);
    }

    public void load() {
        if (!ShooterGainStore.persist) return;
        try {
            for (String line : SafeFile.read(file()).split("\n")) read(line);
        } catch (IOException | RuntimeException ignored) {
            // not readable: as if there were none
        }
        if (shots.isEmpty()) start();
    }

    /** Beside the drive loop: a slow write must not hold it up. */
    public void save() {
        if (!ShooterGainStore.persist) return;
        try {
            SafeFile.write(file(), text());
        } catch (IOException | RuntimeException ignored) {
            // can't save: keep going, the old file stays
        }
    }
}
