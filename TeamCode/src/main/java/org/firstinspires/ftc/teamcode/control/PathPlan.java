package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import org.firstinspires.ftc.teamcode.subsystems.ShotZone;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * The way of an auto (control/Auto), ready to be driven (team, 22 Dec 2026: "use Pedro Pathing as example"). The ideas are
 * Pedro's: Bezier curves, a heading that belongs to the place on the path and not to the clock, and braking worked
 * out from what the robot can really do. The code is ours, no library.
 *
 * As text (what the page sends and the hub saves):  speed[s];x,y,heading,mode[i][a][s][wN][,cx,cy[,cx,cy]];...
 *  - speed: percent of the fastest the robot can drive the path (20-100).
 *  - every point after that: field inches and degrees (whole numbers), how the robot points on the way there, and 0-2
 *    points that bend the way (a line, a quadratic, a cubic Bezier curve).
 *  - mode: h = turns evenly to the point's heading, f = front first, b = back first (then the point's heading is not used).
 *  - events (team, 22 Dec): i = intake and supply on, on the way to this point (and while it waits there); a = the flower arms
 *    down on the way there; s = it stops there and shoots a burst; wN = it stops there and waits N seconds (before the burst).
 *    s after the speed: a burst at the INIT spot, before it drives. PathEvents runs them.
 *  - flower arms (team, 25 Dec: "it need to have a distance because it gets down, and after gets down it should tuck inside and get balls
 *    out, and leave and lift it back up"): they swing down over the top, in front of the robot. So it always stops before a flower, until
 *    they are down and it points there (armsStops). They stay down until they have room to go up (keepDown).
 *  - loading at a wall or a flower (i and wN): there it doesn't stand at the point, it pushes on until it touches (press).
 *  - "100s" and no points: it only shoots.
 *
 * Built once into a table of places a fraction of an inch apart: where, which way, which heading, how fast at most.
 * No hardware in here: the PC tests run it. Inches, seconds, radians, field frame.
 */
public final class PathPlan {

    public static final int MAX_POINTS = 20;
    private static final double STEP_IN = 0.4;
    /** Front / back first: this many inches to turn into the path's direction, per radian. */
    private static final double TURN_IN_PER_RAD = 10;

    /** The table: distance driven, place, target heading (not wrapped), fastest speed there, heading change per inch. */
    final double[] s, x, y, h, v, hRate;
    /** Way from this place to the next one (field direction). */
    final double[] ux, uy;
    /** A corner sharper than CORNER_RAD here: the robot must get there before it goes on. */
    final boolean[] corner;
    /** Intake and supply on, from this place to the next one. */
    final boolean[] intake;
    /** Flower arms down, from this place to the next one. */
    final boolean[] arms;
    /** Where it stops on the way, in order (0 = the INIT spot), if it shoots there, and how long it waits first (s). */
    final int[] stops;
    final boolean[] shoots;
    final double[] waits;
    /** It also stands there until the flower arms are down: about so long (s), 0 = no stop for them. */
    final double[] lowerS;
    /** It loads at this stop and has a wall or a flower in front of it: it pushes against it with this power, 0 = it stands (PATH_PRESS_POWER). */
    final double[] press;
    /** ... and to the side, in a corner (+ = left). */
    final double[] side;
    /** Seconds of driving from each stop to the end, without the later stops. */
    final double[] driveAfter;
    /** Planned seconds from START until it gets to each place. */
    final double[] t;
    final int n;
    /** It starts on the blue side (y above 0), so it shoots at the blue hive. */
    public final boolean blue;
    /** Seconds it should take. */
    public final double seconds;
    /** What the robot would touch, where it can't score from and which Auto rules it breaks, "" = nothing. */
    public final String warning;
    /** Why the robot may not start here in a match (G304), "" = it may. */
    public final String startNote;
    /** What it scores if every pollen goes in, and of that: how often the hive tips, leaving the wall, parking. */
    public final int points, tips;
    public final boolean leaves, parks;

    static final double CORNER_RAD = 0.5;


    /** @param halts  {place, 1 = shoots there, waits (s), waits for the flower arms (s)} */
    private PathPlan(List<double[]> places, double speed, List<double[]> halts, boolean[] loads, boolean[] flowers) {
        n = places.size();
        blue = places.get(0)[1] > 0;
        intake = loads;
        arms = flowers;
        t = new double[n];
        stops = new int[halts.size()];
        shoots = new boolean[stops.length];
        waits = new double[stops.length];
        lowerS = new double[stops.length];
        press = new double[stops.length];
        side = new double[stops.length];
        driveAfter = new double[stops.length];
        for (int i = 0; i < stops.length; i++) {
            stops[i] = (int) halts.get(i)[0];
            shoots[i] = halts.get(i)[1] > 0;
            waits[i] = halts.get(i)[2];
            lowerS[i] = halts.get(i)[3];
        }
        s = new double[n]; x = new double[n]; y = new double[n]; h = new double[n];
        v = new double[n]; hRate = new double[n]; ux = new double[n]; uy = new double[n];
        corner = new boolean[n];
        for (int i = 0; i < n; i++) {
            double[] p = places.get(i);
            x[i] = p[0]; y[i] = p[1]; h[i] = p[2];
            if (i > 0) s[i] = s[i - 1] + Math.hypot(x[i] - x[i - 1], y[i] - y[i - 1]);
        }
        for (int i = 0; i + 1 < n; i++) {
            double d = s[i + 1] - s[i];
            ux[i] = (x[i + 1] - x[i]) / d;
            uy[i] = (y[i + 1] - y[i]) / d;
            hRate[i] = (h[i + 1] - h[i]) / d;
        }
        if (n > 1) {
            ux[n - 1] = ux[n - 2]; uy[n - 1] = uy[n - 2]; hRate[n - 1] = hRate[n - 2];
        }
        keepDown();
        for (int k = 0; k < stops.length; k++) {
            press[k] = pressAt(k);
            side[k] = sideAt(k);
        }
        limits(speed);
        seconds = time();
        StringBuilder all = new StringBuilder();
        for (String one : new String[]{touches(), noRoom(), misses(), otherSide(), seconds <= AUTO_S ? "" : "needs longer than the 30 s of Auto"})
            if (!one.isEmpty()) all.append(all.length() == 0 ? "" : " and ").append(one);
        warning = all.toString();
        startNote = startNote();
        leaves = n > 1 && !atWall(n - 1, 0.5);
        parks = overlap(loadingZone(), n - 1, 0, 0);
        tips = tips();
        points = 20 * tips + (leaves ? 3 : 0) + (parks ? 5 : 0);
    }

    /** Auto (s); more than a burst from a flywheel that already spins: one from rest (s). */
    public static final double AUTO_S = 30;
    private static final double FROM_REST_S = 0.9;

    /** The robot's top speed going this way (dir = field direction - heading), turning this much per inch, at full power. */
    static double topSpeed(double dir, double turnPerIn) {
        double f = Math.abs(Math.cos(dir)), l = Math.abs(Math.sin(dir));
        double freeTurn = DRIVE_FREE_RPM * 2 * Math.PI / 60 * DRIVE_WHEEL_RADIUS_MM / DRIVE_TURN_ARM_MM;
        double perIps = f / ODO_PREDICT_FORWARD_IPS + l / ODO_PREDICT_LEFT_IPS + Math.abs(turnPerIn) / freeTurn;
        double friction = f * ODO_PREDICT_FORWARD_FRICTION + l * ODO_PREDICT_LEFT_FRICTION;
        return Math.max(1, (PATH_POWER - friction) / perIps);
    }

    private void limits(double speed) {
        for (int i = 0; i < n; i++) {
            double dir = Math.atan2(uy[i], ux[i]) - h[i];
            v[i] = speed * Math.min(topSpeed(dir, hRate[i]), PATH_TURN_MAX / Math.max(1e-6, Math.abs(hRate[i])));
            if (i > 0) {
                v[i] = Math.min(v[i], speed * topSpeed(Math.atan2(uy[i - 1], ux[i - 1]) - h[i], hRate[i - 1]));
                double cos = Math.max(-1, Math.min(1, ux[i] * ux[i - 1] + uy[i] * uy[i - 1])), bend = Math.acos(cos);
                corner[i] = i < n - 1 && bend > CORNER_RAD;
                if (bend > 1e-4) {
                    // a curve: what the tiles hold sideways. A corner: as fast as it is cut by no more than PATH_CUT_IN
                    double curve = PATH_SIDE_IPS2 * (s[i] - s[i - 1]) / bend, half = Math.cos(bend / 2);
                    double cut = PATH_SIDE_IPS2 * PATH_CUT_IN * half / Math.max(1e-6, 1 - half);
                    v[i] = Math.min(v[i], Math.sqrt(bend > CORNER_RAD ? cut : Math.max(curve, cut)));
                }
            }
        }
        v[n - 1] = 0;
        for (int i : stops) {
            v[i] = 0;
            corner[i] = false;
        }
        for (int i = n - 2; i >= 0; i--)                                   // slow enough to brake for what comes
            v[i] = Math.min(v[i], Math.sqrt(v[i + 1] * v[i + 1] + 2 * PATH_BRAKE_IPS2 * (s[i + 1] - s[i])));
    }

    private double time() {
        double sum = 0, now = 0, drive = 0;
        for (int i = 0, k = 0; ; i++) {
            t[i] = sum;
            if (k < stops.length && stops[k] == i) {
                driveAfter[k] = drive;
                sum += stopSeconds(k);
                now = 0;
                k++;
                if (i == n - 1) return driven(sum, drive);
            }
            if (i == n - 1) return driven(sum + 0.3, drive + 0.3);        // settling on the last point
            double d = s[i + 1] - s[i];
            // the faster it is, the less the motors can still speed it up
            double top = topSpeed(Math.atan2(uy[i], ux[i]) - h[i], hRate[i]);
            double gain = Math.max(5, Math.min(PATH_ACCEL_IPS2, (top - now) / ODO_PREDICT_FORWARD_LAG_S));
            double next = Math.min(v[i + 1], Math.sqrt(now * now + 2 * gain * d));
            double took = 2 * d / Math.max(2, now + next);
            sum += took;
            drive += took;
            now = next;
        }
    }

    private double driven(double all, double drive) {
        for (int k = 0; k < stops.length; k++) driveAfter[k] = drive - driveAfter[k];
        return all;
    }

    /** How long it stands at stop k: the wait, and the burst (with the flywheel from rest at the start and after loading). */
    private double stopSeconds(int k) {
        int i = stops[k];
        return stands(k) + (shoots[k] ? PATH_SHOT_S + (i == 0 || intake[i - 1] ? Math.max(0, FROM_REST_S - waits[k]) : 0) : 0);
    }
    /** ... before the burst: the wait, and the flower arms get down meanwhile. */
    private double stands(int k) { return Math.max(waits[k], lowerS[k]); }

    /** What it needs from stop k on to shoot the next burst and then drive to the end (s), without waiting to load anywhere. 0 = no burst comes. */
    double toShoot(int k) {
        double sum = driveAfter[k];
        for (int j = k + 1; j < stops.length; j++) {
            boolean loads = stops[j] > 0 && intake[stops[j] - 1] && !shoots[j];
            sum += shoots[j] ? stopSeconds(j) : loads ? lowerS[j] : stands(j);
            if (shoots[j]) return sum;
        }
        return 0;
    }
    /** Waits to load, all together (s): with 4 in, or late, they are shorter. */
    public double loadWaits() {
        double sum = 0;
        for (int k = 0; k < stops.length; k++) if (stops[k] > 0 && intake[stops[k] - 1] && !shoots[k]) sum += stands(k) - lowerS[k];
        return sum;
    }

    public double length() { return s[n - 1]; }
    /** Bursts on the way. */
    public int bursts() {
        int count = 0;
        for (boolean one : shoots) if (one) count++;
        return count;
    }
    public boolean hasIntake() { return loadsBetween(0, n - 1); }
    /** The intake runs somewhere between these two places. */
    boolean loadsBetween(int from, int to) {
        for (int i = from; i < to; i++) if (intake[i]) return true;
        return false;
    }
    /** The first stop from this one on where it shoots (0 = the first stop), or -1. */
    public int nextShot(int stop) {
        for (int k = stop; k < stops.length; k++) if (shoots[k]) return k;
        return -1;
    }
    /** Where stop k is: {x, y, heading}. */
    public double[] stopPlace(int k) { return new double[]{x[stops[k]], y[stops[k]], h[stops[k]]}; }

    private String misses() {
        for (int k = 0; k < stops.length; k++) {
            int i = stops[k];
            if (shoots[k] && !ShotZone.at(blue, x[i], y[i], h[i]).inZone) return "can't score from x " + Math.round(x[i]) + ", y " + Math.round(y[i]);
        }
        return "";
    }

    /**
     * How often the hive tips if every pollen goes in: a cell tips at 7 balls (team: "7ball tip the hive"), 3 nectar are in the
     * raised one at the start, and then the other cell is up. 4 pollen are preloaded; the intake on the way fills the robot again.
     */
    private int tips() {
        int count = 0, inCell = 3, balls = BALLS_PER_BURST, from = 0;
        boolean farUp = false;
        for (int k = 0; k < stops.length; k++) if (shoots[k]) {
            if (loadsBetween(from, stops[k])) balls = BALLS_PER_BURST;
            if (ShotZone.isFarCell(blue, x[stops[k]]) == farUp) inCell += balls;
            balls = 0;
            from = stops[k];
            if (inCell < 7) continue;
            count++;
            inCell = 0;
            farUp = !farUp;
        }
        return count;
    }

    /** What happens when, for the page: {seconds, x, y, heading, 1 = flower arms down} about every inch and at the stops. */
    public List<double[]> play() {
        List<double[]> out = new ArrayList<>();
        double said = -9;
        for (int i = 0, k = 0; i < n; i++) {
            boolean stop = k < stops.length && stops[k] == i;
            if (!stop && s[i] - said < 1 && i < n - 1) continue;
            said = s[i];
            double down = arms[stop ? Math.max(0, i - 1) : i] ? 1 : 0;       // they move when it drives on from a stop
            out.add(new double[]{t[i], x[i], y[i], h[i], down});
            if (stop) out.add(new double[]{t[i] + stopSeconds(k++), x[i], y[i], h[i], down});
        }
        return out;
    }

    /** ... and as parts {what: 0 drive, 1 load, 2 wait, 3 shoot; from (s); to (s)}. */
    public List<double[]> parts() {
        List<double[]> out = new ArrayList<>();
        double from = 0;
        for (int i = 0, k = 0; i < n; i++) {
            boolean stop = k < stops.length && stops[k] == i, change = i > 0 && i < n - 1 && intake[i] != intake[i - 1];
            if ((stop || change || i == n - 1) && i > 0 && t[i] > from) {
                out.add(new double[]{intake[i - 1] ? 1 : 0, from, t[i]});
                from = t[i];
            }
            if (!stop) continue;
            double end = t[i] + stopSeconds(k), shooting = t[i] + stands(k);
            if (stands(k) > 0) out.add(new double[]{i > 0 && intake[i - 1] ? 1 : 2, from, shooting});
            if (shoots[k]) out.add(new double[]{3, shooting, end});
            from = end;
            k++;
        }
        return out;
    }

    // ------------------------------------------------------------------ what is in the way

    /**
     * The hives' frame and the four flowers at the walls: {x, y, half x, half y}. The frame (figure 9-8) has a side beyond each
     * hive, 38.95 in long like the hives (towards the audience, +x), 49.46 in from one to the other (red y below 0, blue above).
     */
    private static final double[][] THINGS = {
            {0, -24.73, 19.48, 0.75}, {0, 24.73, 19.48, 0.75},
            {-24, 69.25, 2.75, 2.75}, {69.25, 24, 2.75, 2.75}, {24, -69.25, 2.75, 2.75}, {-69.25, -24, 2.75, 2.75}};

    /** For the page's drawing. */
    public static double[][] things() { return THINGS; }

    private String touches() {
        for (int i = 0; i < n; i++) {
            if (atWall(i, -0.6)) return at("a wall", i);                   // only with what surely belongs to the robot
            double gap = s[i] < 6 ? 0 : 1;                                 // it can drive an inch beside the path; at INIT it stands
            for (int k = 0; k < THINGS.length; k++)
                if (k < 2 || !armsDown(i) ? overlap(THINGS[k], i, ROBOT_SIZE_UNSURE_IN, gap) : beside(THINGS[k], i))   // arms down: it wants to be at a flower
                    return at(k < 2 ? "the hive frame" : "a flower", i);
        }
        return "";
    }

    private boolean armsDown(int i) { return arms[i] || arms[Math.max(0, i - 1)]; }

    /** The flower arms are down and touch this flower from the side: it belongs between them. */
    private boolean beside(double[] flower, int i) {
        double off = Math.abs((flower[1] - y[i]) * Math.cos(h[i]) - (flower[0] - x[i]) * Math.sin(h[i]));
        return off > Math.min(ROBOT_LEFT_IN, ROBOT_RIGHT_IN) - flower[2] && overlap(flower, i, 0, 0);
    }

    // The flower arms on their way down or up reach ROBOT_FRONT_SWING_IN: not onto a flower, the hive frame or a wall.

    /** It stops this much (in) before the arms could reach a flower: still turning there, their corner reaches 1.7 in further. */
    private static final double TURN_ROOM_IN = 2.5;

    /** On their way they would reach a flower from here, or miss it by less than this (in). */
    private boolean flowerInSwing(int i, double gap) {
        for (int k = 2; k < THINGS.length; k++) if (overlap(THINGS[k], i, ROBOT_FRONT_SWING_IN, ROBOT_SIZE_UNSURE_IN, gap)) return true;
        return false;
    }

    private boolean canSwing(int i) {
        for (double[] p : corners(i, ROBOT_FRONT_SWING_IN)) if (Math.max(Math.abs(p[0]), Math.abs(p[1])) > FIELD_SIZE_IN / 2) return false;
        return !flowerInSwing(i, 1) && !overlap(THINGS[0], i, ROBOT_FRONT_SWING_IN, 0, 0) && !overlap(THINGS[1], i, ROBOT_FRONT_SWING_IN, 0, 0);
    }

    /** The flower arms go up only where they have room: until then they stay down. */
    private void keepDown() {
        for (int i = 1; i < n - 1; i++) if (arms[i - 1] && !arms[i] && !canSwing(i)) arms[i] = true;
    }

    private boolean armsStart(int i) { return arms[i] && (i == 0 || !arms[i - 1]); }

    private String noRoom() {
        for (int i = 0; i < n - 1; i++)
            if (armsStart(i) && !canSwing(i)) return "has no room to lower the flower arms near x " + Math.round(x[i]) + ", y " + Math.round(y[i]);
        return "";
    }

    /** Where it stops until the flower arms are down (FLOWER_DOWN_S), as halts: the last place before they would reach the flower. */
    private List<double[]> armsStops() {
        List<double[]> out = new ArrayList<>();
        for (int i = 0; i < n - 1; i++) {
            if (!armsStart(i)) continue;
            int near = i;
            while (near < n && arms[Math.max(i, near - 1)] && !flowerInSwing(near, TURN_ROOM_IN)) near++;
            if (near == n || !arms[Math.max(i, near - 1)]) continue;       // not at a flower
            int place = Math.max(i + 1, near - 1);
            while (place + 1 < n && arms[place] && Math.abs(hRate[place]) > 0.02 && !flowerInSwing(place + 1, 1)) place++;    // the turn first, if there is room
            out.add(new double[]{place, 0, 0, Math.max(0.02, FLOWER_DOWN_S - (t[place] - t[i + 1]))});   // from i + 1: it may stand at i before
        }
        return out;
    }

    private double pressAt(int k) {
        int i = stops[k];
        if (i == 0 || !intake[i - 1] || shoots[k] || waits[k] <= 0) return 0;
        if (arms[i - 1]) {
            for (int f = 2; f < THINGS.length; f++) if (overlap(THINGS[f], i, 0, 0)) return PATH_PRESS_FLOWER_POWER;
            return 0;
        }
        double c = Math.cos(h[i]), sn = Math.sin(h[i]), half = FIELD_SIZE_IN / 2;
        double toWall = Math.min((half - Math.signum(c) * x[i]) / Math.max(1e-6, Math.abs(c)), (half - Math.signum(sn) * y[i]) / Math.max(1e-6, Math.abs(sn)));
        return toWall - front(i) < PATH_PRESS_IN ? PATH_PRESS_POWER : 0;
    }

    /** ... and in a corner to the side as well, + = left: the garden's last pollen lies right in it. */
    private double sideAt(int k) {
        int i = stops[k];
        if (press[k] == 0 || arms[i - 1]) return 0;
        double c = Math.cos(h[i]), sn = Math.sin(h[i]), half = FIELD_SIZE_IN / 2;
        for (int left = -1; left <= 1; left += 2) {
            double dx = -sn * left, dy = c * left;
            double toWall = Math.min((half - Math.signum(dx) * x[i]) / Math.max(1e-6, Math.abs(dx)), (half - Math.signum(dy) * y[i]) / Math.max(1e-6, Math.abs(dy)));
            if (toWall - (left > 0 ? ROBOT_LEFT_IN : ROBOT_RIGHT_IN) < PATH_PRESS_IN) return left * PATH_PRESS_SIDE_POWER;
        }
        return 0;
    }

    /** How far the robot reaches forward here (the flower arms stick out when they are down). */
    private double front(int i) { return armsDown(i) ? ROBOT_FRONT_ARMS_IN : ROBOT_FRONT_IN; }

    private double[][] corners(int i) { return corners(i, front(i)); }

    /** The robot's corners here: {x, y} front left, front right, back left, back right. */
    private double[][] corners(int i, double front) {
        double c = Math.cos(h[i]), sn = Math.sin(h[i]);
        double[][] out = new double[4][];
        for (int k = 0; k < 4; k++) {
            double a = k < 2 ? front : -ROBOT_BACK_IN, b = k % 2 == 0 ? ROBOT_LEFT_IN : -ROBOT_RIGHT_IN;
            out[k] = new double[]{x[i] + a * c - b * sn, y[i] + a * sn + b * c};
        }
        return out;
    }

    /** Nearer to a wall than this (in). */
    private boolean atWall(int i, double gap) {
        for (double[] p : corners(i)) if (Math.max(Math.abs(p[0]), Math.abs(p[1])) > FIELD_SIZE_IN / 2 - gap) return true;
        return false;
    }

    /** Inches the robot is over the middle line, on the other alliance's side. */
    private double over(int i) {
        double most = -99;
        for (double[] p : corners(i)) most = Math.max(most, blue ? -p[1] : p[1]);
        return most;
    }

    private String otherSide() {
        for (int i = 0; i < n; i++) if (over(i) > 1) return "drives over the middle line (G402) near x " + Math.round(x[i]) + ", y " + Math.round(y[i]);
        return "";
    }

    private double[] loadingZone() { return blue ? new double[]{36, 66.5, 12, 5.5} : new double[]{-36, -66.5, 12, 5.5}; }

    private String startNote() {
        if (!atWall(0, 1.2)) return "it doesn't touch a wall";
        if (over(0) > 0.5) return "it isn't fully on its own side";
        if (overlap(loadingZone(), 0, 0, 0)) return "it stands in the loading zone";
        for (int k = 2; k < THINGS.length; k++) if (overlap(THINGS[k], 0, 0, 0)) return "it touches a flower";
        return "";
    }

    private String at(String what, int i) { return "comes too close to " + what + " near x " + Math.round(x[i]) + ", y " + Math.round(y[i]); }

    /** The robot here (more inches bigger except at its back) is closer than gap to a box that isn't turned. */
    private boolean overlap(double[] t, int i, double more, double gap) { return overlap(t, i, front(i), more, gap); }

    private boolean overlap(double[] t, int i, double front, double more, double gap) {
        double c = Math.cos(h[i]), s = Math.sin(h[i]);
        double mf = (front + more - ROBOT_BACK_IN) / 2, hf = (front + more + ROBOT_BACK_IN) / 2 + gap;
        double ml = (ROBOT_LEFT_IN - ROBOT_RIGHT_IN) / 2, hl = (ROBOT_LEFT_IN + ROBOT_RIGHT_IN) / 2 + more + gap;
        double dx = t[0] - (x[i] + mf * c - ml * s), dy = t[1] - (y[i] + mf * s + ml * c), ac = Math.abs(c), as = Math.abs(s);
        return Math.abs(dx) < t[2] + hf * ac + hl * as && Math.abs(dy) < t[3] + hf * as + hl * ac
                && Math.abs(dx * c + dy * s) < hf + t[2] * ac + t[3] * as
                && Math.abs(-dx * s + dy * c) < hl + t[2] * as + t[3] * ac;
    }

    // ------------------------------------------------------------------ text -> path

    /** The text is a path (whatever its start). */
    public static boolean isPath(String text) { return parse(text, 0, 0, 0) != null; }

    /** The path from this start (inches, radians), or null: not a path. */
    public static PathPlan parse(String text, double startX, double startY, double startH) {
        if (text == null || text.length() > 1200) return null;
        String[] parts = text.split(";", -1);
        if (parts.length > MAX_POINTS + 1) return null;
        List<double[]> places = new ArrayList<>(), stops = new ArrayList<>();
        List<Integer> loads = new ArrayList<>(), flowers = new ArrayList<>();    // first and last place, first and last ...
        places.add(new double[]{startX, startY, startH});
        try {
            boolean first = parts[0].endsWith("s");
            int speed = Integer.parseInt(first ? parts[0].substring(0, parts[0].length() - 1) : parts[0]);
            if (speed < 20 || speed > 100) return null;
            if (first) stops.add(new double[]{0, 1, 0, 0});
            else if (parts.length < 2) return null;
            for (int k = 1; k < parts.length; k++) {
                String[] f = parts[k].split(",", -1);
                if (f.length != 4 && f.length != 6 && f.length != 8 || !f[3].matches("[hfb]i?a?s?(w\\d{1,2})?")) return null;
                double[] from = places.get(places.size() - 1);
                double[] px = new double[f.length / 2], py = new double[f.length / 2];       // start, bends, end
                px[0] = from[0];
                py[0] = from[1];
                int last = px.length - 1;
                px[last] = inches(f[0]);
                py[last] = inches(f[1]);
                for (int c = 1; c < last; c++) {
                    px[c] = inches(f[2 + 2 * c]);
                    py[c] = inches(f[3 + 2 * c]);
                }
                int deg = Integer.parseInt(f[2]);
                if (deg < 0 || deg >= 360) return null;
                int before = places.size() - 1;
                add(places, px, py, f[3].charAt(0), Math.toRadians(deg), from[2]);
                int now = places.size() - 1;
                if (f[3].indexOf('i') > 0) Collections.addAll(loads, before, now);
                if (f[3].indexOf('a') > 0) Collections.addAll(flowers, before, now);
                int w = f[3].indexOf('w');
                double shoots = f[3].indexOf('s') > 0 ? 1 : 0, waits = w > 0 ? Integer.parseInt(f[3].substring(w + 1)) : 0;
                if (shoots + waits == 0) continue;
                double[] same = stops.isEmpty() ? null : stops.get(stops.size() - 1);
                if (same == null || same[0] != now) stops.add(new double[]{now, shoots, waits, 0});
                else {                                                       // the same place twice
                    same[1] = Math.max(same[1], shoots);
                    same[2] += waits;
                }
            }
            if (parts.length > 1 && places.size() < 3) return null;
            boolean[] intake = spans(places.size(), loads), arms = spans(places.size(), flowers);
            PathPlan plan = new PathPlan(places, speed / 100.0, stops, intake, arms);
            List<double[]> more = plan.armsStops();
            if (more.isEmpty()) return plan;
            for (double[] one : more) {                                      // in order, and only one at a place
                int k = 0;
                while (k < stops.size() && stops.get(k)[0] < one[0]) k++;
                if (k < stops.size() && stops.get(k)[0] == one[0]) stops.get(k)[3] = one[3];
                else stops.add(k, one);
            }
            return new PathPlan(places, speed / 100.0, stops, intake, arms);
        } catch (NumberFormatException e) {
            return null;
        }
    }

    private static boolean[] spans(int n, List<Integer> ends) {
        boolean[] out = new boolean[n];
        for (int k = 0; k < ends.size(); k += 2) Arrays.fill(out, ends.get(k), ends.get(k + 1), true);
        return out;
    }

    /** The same path from the other alliance's side: half a turn around the field's middle. */
    public static String turned(String text) {
        String[] parts = text.split(";", -1);
        StringBuilder out = new StringBuilder(parts[0]);
        for (int k = 1; k < parts.length; k++) {
            String[] f = parts[k].split(",", -1);
            for (int i = 0; i < f.length; i++)
                out.append(i == 0 ? ';' : ',').append(i == 3 ? f[i] : String.valueOf(i == 2 ? (Integer.parseInt(f[i]) + 180) % 360 : -Integer.parseInt(f[i])));
        }
        return out.toString();
    }

    /** The same path at this speed (percent). */
    public static String atSpeed(String text, int percent) { return text.replaceFirst("^\\d+", String.valueOf(percent)); }

    private static double inches(String text) {
        int in = Integer.parseInt(text);
        if (Math.abs(in) > 72) throw new NumberFormatException();
        return in;
    }

    /** One Bezier curve, its first place is there already. */
    private static void add(List<double[]> places, double[] px, double[] py, char mode, double heading, double from) {
        double way = 0;
        for (int i = 1; i < px.length; i++) way += Math.hypot(px[i] - px[i - 1], py[i] - py[i - 1]);
        if (way < 0.5) return;                                             // the same place twice
        int first = places.size(), count = (int) Math.ceil(way / STEP_IN);
        double lastX = px[0], lastY = py[0], total = 0;
        List<Double> dist = new ArrayList<>(), dir = new ArrayList<>();
        for (int i = 1; i <= count; i++) {
            double[] p = bezier(px, py, (double) i / count);
            double d = Math.hypot(p[0] - lastX, p[1] - lastY);
            if (d < 0.02 && i < count || d < 1e-6) continue;               // too close to have a direction
            total += d;
            dist.add(total);
            dir.add(Math.atan2(p[1] - lastY, p[0] - lastX));
            places.add(new double[]{p[0], p[1], 0});
            lastX = p[0];
            lastY = p[1];
        }
        if (mode == 'h') {
            double turn = wrap(heading - from);
            for (int i = 0; i < dist.size(); i++) places.get(first + i)[2] = from + turn * dist.get(i) / total;
            return;
        }
        // front / back first: the path's direction, reached in the first inches
        double back = mode == 'b' ? Math.PI : 0, off = wrap(from - dir.get(0) - back), before = from - off;
        double blend = Math.min(total, Math.abs(off) * TURN_IN_PER_RAD);
        for (int i = 0; i < dist.size(); i++) {
            before += wrap(dir.get(i) + back - before);
            places.get(first + i)[2] = before + (dist.get(i) < blend ? off * (1 - dist.get(i) / blend) : 0);
        }
    }

    private static double[] bezier(double[] px, double[] py, double t) {
        double[] a = px.clone(), b = py.clone();
        for (int k = a.length - 1; k > 0; k--)
            for (int i = 0; i < k; i++) {
                a[i] += (a[i + 1] - a[i]) * t;
                b[i] += (b[i + 1] - b[i]) * t;
            }
        return new double[]{a[0], b[0]};
    }

    static double wrap(double a) { return Math.IEEEremainder(a, 2 * Math.PI); }
}
