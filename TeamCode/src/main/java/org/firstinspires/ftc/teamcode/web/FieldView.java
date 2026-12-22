package org.firstinspires.ftc.teamcode.web;

import org.firstinspires.ftc.teamcode.control.Auto;
import org.firstinspires.ftc.teamcode.control.PathPlan;
import org.firstinspires.ftc.teamcode.subsystems.ShotZone;
import org.firstinspires.ftc.teamcode.subsystems.StatusLight;
import org.firstinspires.ftc.teamcode.subsystems.SimShotDatabase;

import org.firstinspires.ftc.teamcode.tuning.AutoStore;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * The live position for the two field views:
 *  - the web page (FieldViewWeb: http://192.168.43.1:8080/33541), HOME / PRACTICE ONLY;
 *  - the Driver Station map (mapText, in the TeleOp telemetry), the one allowed at events.
 * Plain Java (no Android, no hardware), so it can be tested on a PC.
 *
 * The OpMode publishes once per loop (Localizer.publishView, DriveAssist.publishView) and only
 * copies a few numbers under a lock. A trail point is kept at most every SAMPLE_S (50 a second),
 * the newest BUF of them (82 s). The web server's own thread builds the page's data (json).
 *
 * Frame: the Localizer's field frame, inches and radians, x right, y up, heading counter-clockwise
 * from +x. Without a Limelight fix that is the odometry frame: (0, 0) and heading 0 = where and
 * how the robot stood at INIT. When the Limelight first puts the robot on the field, the frame
 * jumps: the trail starts again (a new "run" for the page).
 */
public final class FieldView {

    private FieldView() { }

    // Web handler publishes a complete immutable placement for the OpMode thread.
    private static volatile FieldStart placed;
    /** This run's own: the auto's INIT spot, or where Auto ended (for the TeleOp after it). */
    private static volatile FieldStart known;
    /** Where the robot stood at INIT, null = nobody said. */
    public static FieldStart getStart() {
        FieldStart own = known;
        return own != null ? own : placed;
    }

    /** Placed on the page. */
    static void setStart(FieldStart value) { placed = value; }

    private static double volts = 0;
    private static int balls = -1;
    private static StatusLight.Sign light;
    /** For the page: battery, balls in the robot (-1: no color sensor), what the RGB light says. */
    public static void setRobot(double batteryVolts, int ballsIn, StatusLight.Sign sign) {
        synchronized (lock) {
            light = sign;
            volts = batteryVolts;
            balls = ballsIn;
        }
    }

    // Same dimensions as the generated presets, available even before an OpMode starts.
    private static final String HIVE_LAYOUT = ",\"hives\":{\"offset\":" + SimShotDatabase.CELL_OFFSET_IN
            + ",\"redY\":" + SimShotDatabase.RED_INIT_Y + ",\"halfX\":" + SimShotDatabase.CELL_HALF_X
            + ",\"halfY\":" + SimShotDatabase.CELL_HALF_Y + ",\"initX\":" + SimShotDatabase.RED_INIT_X + "}";

    private static String shotColor, shotText;
    private static boolean shooterOn;
    private static ShotZone shotZone;

    public static void setShot(String color, String text, boolean enabled, ShotZone zone) {
        synchronized (lock) {
            shotColor = color;
            shotText = text;
            shooterOn = enabled;
            shotZone = zone;
        }
    }

    static final int BUF = 4096;
    static final double SAMPLE_S = 0.02;
    static final int MAP_COLS = 24, MAP_ROWS = 12;          // 6 in x 12 in a character
    static final double MAP_CELL_X = 6, MAP_CELL_Y = 12;

    private static final Object lock = new Object();
    private static final double[] sT = new double[BUF], sX = new double[BUF], sY = new double[BUF], sH = new double[BUF];
    private static long seq = 0;                 // trail points kept this run; the newest is seq - 1
    private static int run = 0;                  // +1 at every OpMode start and frame jump
    private static long runStartNs = System.nanoTime(), lastPubNs = 0;
    private static boolean active = false;
    private static String opMode = "";

    private static boolean pos, hdg, setUp, onField;
    private static double x, y, h, speed, omega, loopMs;
    private static String state = "";
    private static boolean holdSpot, holdHeading;
    private static double holdX, holdY, holdH;

    // ------------------------------------------------------------------ OpMode side

    public static void begin(String name) { begin(name, null); }

    /** An OpMode started: the trail starts empty. at = where the robot stood at INIT if this OpMode knows it, null = the page's spot. */
    public static void begin(String name, FieldStart at) {
        known = at;
        synchronized (lock) {
            balls = -1;
            volts = 0;
            run++;
            seq = 0;
            active = true;
            shotColor = null;
            light = null;
            opMode = name == null ? "" : name;
            runStartNs = System.nanoTime();
            lastPubNs = 0;
            loopMs = 0;
            pos = hdg = setUp = onField = false;
            holdSpot = holdHeading = false;
            state = "";
        }
    }

    /** The OpMode stopped (the page then says so instead of showing an old pose as live). */
    public static void end() {
        synchronized (lock) {
            active = false;
            shotColor = null;
            light = null;
            holdSpot = holdHeading = false;
        }
    }

    /**
     * This loop's pose, field frame.
     * @param hasPos  position known (Pinpoint + setup)
     * @param hasHdg  heading known (Pinpoint gyro)
     */
    public static void publish(boolean hasPos, boolean hasHdg, boolean isSetUp, boolean isOnField,
                               double fx, double fy, double fh, double spd, double w, String st) {
        long now = System.nanoTime();
        synchronized (lock) {
            if (lastPubNs != 0) {
                double ms = (now - lastPubNs) * 1e-6;
                loopMs = loopMs == 0 ? ms : loopMs + 0.1 * (ms - loopMs);
            }
            lastPubNs = now;
            if (isOnField && !onField && seq > 0) {      // Limelight put it on the field: frame jumped
                run++;
                seq = 0;
            }
            pos = hasPos; hdg = hasHdg; setUp = isSetUp; onField = isOnField;
            x = fx; y = fy; h = fh; speed = spd; omega = w;
            state = st == null ? "" : st;
            double t = (now - runStartNs) * 1e-9;
            if (hasPos && finite(fx) && finite(fy) && finite(fh)
                    && (seq == 0 || t - sT[(int) ((seq - 1) % BUF)] >= SAMPLE_S)) {
                int i = (int) (seq % BUF);
                sT[i] = t; sX[i] = fx; sY[i] = fy; sH[i] = fh;
                seq++;
            }
        }
    }

    /** What the holds hold this loop (field frame): the counter hit's spot, the heading hold's heading. */
    public static void setHold(boolean spot, double sx, double sy, boolean heading, double sh) {
        synchronized (lock) {
            holdSpot = spot; holdX = sx; holdY = sy;
            holdHeading = heading; holdH = sh;
        }
    }

    // ------------------------------------------------------------------ web page data

    /**
     * The page's data: the newest pose and the trail points it has not had yet.
     * @param clientRun the run the page has (-1: none)
     * @param since     the trail points it has (the next one it wants)
     */
    public static String json(int clientRun, long since) {
        long now = System.nanoTime();
        int r, n;
        long from, sq;
        double[] t, xs, ys, hs;
        boolean act, p, hd, su, of, hsp, hhd;
        double px, py, ph, v, w, lm, hx, hy, hh, age;
        String op, st;
        double battery;
        int inside;
        StatusLight.Sign sign;
        String color, description;
        boolean enabled;
        ShotZone zone;
        synchronized (lock) {
            color = shotColor;
            description = shotText;
            enabled = shooterOn;
            zone = shotZone;
            battery = volts;
            inside = balls;
            sign = light;
            r = run;
            sq = seq;
            long oldest = Math.max(0, seq - BUF);
            from = (clientRun == run && since >= oldest && since <= seq) ? since : oldest;
            n = (int) (seq - from);
            t = new double[n]; xs = new double[n]; ys = new double[n]; hs = new double[n];
            for (int k = 0; k < n; k++) {
                int i = (int) ((from + k) % BUF);
                t[k] = sT[i]; xs[k] = sX[i]; ys[k] = sY[i]; hs[k] = sH[i];
            }
            act = active; op = opMode; st = state;
            p = pos; hd = hdg; su = setUp; of = onField;
            px = x; py = y; ph = h; v = speed; w = omega; lm = loopMs;
            hsp = holdSpot; hhd = holdHeading; hx = holdX; hy = holdY; hh = holdH;
            age = lastPubNs == 0 ? -1 : (now - lastPubNs) * 1e-9;
        }
        StringBuilder sb = new StringBuilder(160 + 40 * n);
        sb.append("{\"run\":").append(r).append(",\"seq\":").append(sq).append(",\"from\":").append(from);
        sb.append(",\"active\":").append(act).append(",\"op\":"); str(sb, op);
        sb.append(",\"age\":"); num(sb, age, 3);
        sb.append(",\"loop\":"); num(sb, lm, 1);
        sb.append(",\"pos\":").append(p).append(",\"hdg\":").append(hd);
        sb.append(",\"setup\":").append(su).append(",\"field\":").append(of);
        sb.append(HIVE_LAYOUT);
        spot(sb.append(",\"start\":"), placed);
        spot(sb.append(",\"at\":"), known);
        sb.append(",\"rev\":").append(AutoStore.getRevision());
        sb.append(",\"volts\":"); num(sb, battery, 2);
        sb.append(",\"balls\":").append(inside);
        if (sign != null) {
            sb.append(",\"light\":[");
            str(sb, sign.color);
            str(sb.append(','), sign.second == null ? sign.color : sign.second);
            str(sb.append(','), sign.means);
            sb.append(']');
        }
        sb.append(",\"x\":"); num(sb, px, 2);
        sb.append(",\"y\":"); num(sb, py, 2);
        sb.append(",\"h\":"); num(sb, ph, 4);
        sb.append(",\"v\":"); num(sb, v, 1);
        sb.append(",\"w\":"); num(sb, w, 3);
        sb.append(",\"state\":"); str(sb, st);
        if (color != null) {
            sb.append(",\"shot\":{\"color\":"); str(sb, color);
            sb.append(",\"text\":"); str(sb, description);
            sb.append(",\"enabled\":").append(enabled);
            if (zone != null) {
                sb.append(",\"zone\":{\"field\":").append(zone.field);
                sb.append(",\"x\":"); num(sb, zone.x, 2);
                sb.append(",\"y\":"); num(sb, zone.y, 2);
                sb.append(",\"radius\":"); num(sb, zone.radius, 2);
                sb.append(",\"tolerance\":"); num(sb, zone.tolerance, 2);
                sb.append(",\"step\":"); num(sb, SimShotDatabase.RANGE_STEP_IN, 2);
                sb.append(",\"axis\":"); num(sb, zone.axis, 6);
                sb.append(",\"halfAngle\":"); num(sb, zone.halfAngle, 6);
                sb.append(",\"point\":["); num(sb, zone.pointX, 3);
                sb.append(','); num(sb, zone.pointY, 3);
                sb.append(','); num(sb, zone.pointHeading, 6);
                sb.append(']');
                if (zone.arcs != null) {
                    sb.append(",\"expected\":"); num(sb, zone.expected, 1);
                    int known = zone.arcs == ZONES[0].arcs ? 0 : zone.arcs == ZONES[1].arcs ? 1 : -1;
                    if (known >= 0) sb.append(",\"cell\":").append(known);        // the page has these from autosJson
                    else {
                        sb.append(",\"arcs\":"); rows(sb, zone.arcs);
                        sb.append(",\"spots\":"); rows(sb, zone.spots);
                    }
                }
                sb.append('}');
            }
            sb.append('}');
        }
        sb.append(",\"hold\":");
        if (hsp) { sb.append('['); num(sb, hx, 2); sb.append(','); num(sb, hy, 2); sb.append(']'); }
        else sb.append("null");
        sb.append(",\"hh\":");
        if (hhd) num(sb, hh, 4); else sb.append("null");
        sb.append(",\"pts\":[");
        for (int k = 0; k < n; k++) {
            if (k > 0) sb.append(',');
            num(sb, t[k], 3); sb.append(',');
            num(sb, xs[k], 2); sb.append(',');
            num(sb, ys[k], 2); sb.append(',');
            num(sb, hs[k], 3);
        }
        sb.append("]}");
        return sb.toString();
    }

    // ------------------------------------------------------------------ Driver Station map

    /**
     * The Driver Station map (legal at events: it is Driver Station telemetry): the 144 x 144 in
     * field as 24 x 12 characters (6 in x 12 in each; a 2 ft tile = 4 x 2, drawn as a
     * checkerboard), the robot as an arrow the way it faces, its trail of the last trailS
     * seconds, the counter hit's spot. Needs a MONOSPACE telemetry. null = no position.
     */
    public static String mapText(double trailS) {
        double rx, ry, rh, hx, hy;
        boolean hs, of;
        int n;
        double[] tx, ty;
        synchronized (lock) {
            if (!pos || seq == 0) return null;
            rx = x; ry = y; rh = h; hs = holdSpot; hx = holdX; hy = holdY; of = onField;
            double tNew = sT[(int) ((seq - 1) % BUF)];
            int max = (int) Math.min(Math.min(seq, BUF), Math.ceil(Math.max(0, trailS) / SAMPLE_S) + 2);
            tx = new double[max]; ty = new double[max];
            n = 0;
            for (int k = 1; k <= max; k++) {
                int i = (int) ((seq - k) % BUF);
                if (tNew - sT[i] > trailS) break;
                tx[n] = sX[i]; ty[n] = sY[i]; n++;
            }
        }
        char[][] g = new char[MAP_ROWS][MAP_COLS];
        for (int r = 0; r < MAP_ROWS; r++)
            for (int c = 0; c < MAP_COLS; c++)
                g[r][c] = ((c / 4 + r / 2) % 2 == 0) ? '.' : ' ';
        for (int k = 0; k < n; k++) {
            int c = col(tx[k]), r = row(ty[k]);
            if (inside(c, r)) g[r][c] = 'o';
        }
        if (hs) {
            int c = col(hx), r = row(hy);
            if (inside(c, r)) g[r][c] = 'X';
        }
        int c = col(rx), r = row(ry);
        boolean off = !inside(c, r);
        c = Math.max(0, Math.min(MAP_COLS - 1, c));
        r = Math.max(0, Math.min(MAP_ROWS - 1, r));
        g[r][c] = arrowFor(rh);

        StringBuilder sb = new StringBuilder((MAP_COLS + 3) * (MAP_ROWS + 4));
        sb.append('+');
        for (int i = 0; i < MAP_COLS; i++) sb.append('-');
        sb.append("+\n");
        for (int row = 0; row < MAP_ROWS; row++) {
            sb.append('|').append(g[row]).append("|\n");
        }
        sb.append('+');
        for (int i = 0; i < MAP_COLS; i++) sb.append('-');
        sb.append("+\n");
        sb.append(String.format(Locale.US, "%s robot  o last %.0f s%s", String.valueOf(arrowFor(rh)),
                trailS, hs ? "  X hold spot" : ""));
        sb.append(of ? "\nfield frame (Limelight), 1 tile = 4 x 2 chars"
                     : "\ncentre = where it stood at INIT, 1 tile = 4 x 2 chars");
        if (off) sb.append(String.format(Locale.US, "\n(robot OFF the map at x %.0f y %.0f: drawn at the edge)", rx, ry));
        return sb.toString();
    }

    static int col(double fx) { return (int) Math.floor((fx + MAP_COLS * MAP_CELL_X / 2) / MAP_CELL_X); }
    static int row(double fy) { return (int) Math.floor((MAP_ROWS * MAP_CELL_Y / 2 - fy) / MAP_CELL_Y); }
    static boolean inside(int c, int r) { return c >= 0 && c < MAP_COLS && r >= 0 && r < MAP_ROWS; }

    static char arrowFor(double hd) {
        double d = Math.toDegrees(Math.atan2(Math.sin(hd), Math.cos(hd)));
        if (d > -45 && d <= 45) return '>';
        if (d > 45 && d <= 135) return '^';
        if (d > -135 && d <= -45) return 'v';
        return '<';
    }

    // ------------------------------------------------------------------ the page's autos

    /** Where a burst can score, for the cell that is raised at the start (0) and the other one (1). */
    private static final ShotZone[] ZONES = {ShotZone.at(false, 1, 0, 0), ShotZone.at(false, -1, 0, 0)};

    /** The field and the robot as the code knows them, the list of autos (for the alliance that is chosen) and the choice. */
    public static String autosJson() {
        boolean blue = AutoStore.isBlue();
        StringBuilder sb = new StringBuilder(4000);
        sb.append("{\"rev\":").append(AutoStore.getRevision()).append(",\"chosen\":");
        str(sb, AutoStore.getChosen().name);
        sb.append(",\"blue\":").append(blue).append(",\"delay\":").append(AutoStore.getDelay());
        sb.append(",\"robot\":"); rows(sb, new double[][]{{ROBOT_FRONT_IN, ROBOT_BACK_IN, ROBOT_LEFT_IN, ROBOT_RIGHT_IN, ROBOT_FRONT_ARMS_IN}});
        sb.append(",\"field\":"); num(sb, FIELD_SIZE_IN, 1);
        sb.append(",\"things\":"); rows(sb, PathPlan.things());
        sb.append(",\"step\":"); num(sb, SimShotDatabase.RANGE_STEP_IN, 2);
        for (int k = 0; k < 2; k++) {
            sb.append(k == 0 ? ",\"zones\":[" : ",").append("{\"arcs\":"); rows(sb, ZONES[k].arcs);
            sb.append(",\"spots\":"); rows(sb, ZONES[k].spots);
            sb.append(k == 0 ? "}" : "}]");
        }
        sb.append(",\"autos\":[");
        String comma = "";
        for (Auto one : AutoStore.all()) {
            Auto a = one.forAlliance(blue);
            PathPlan plan = a.plan();
            sb.append(comma).append("{\"name\":"); str(sb, a.name);
            sb.append(",\"ready\":").append(a.ready).append(",\"start\":\"").append(a.start.text()).append("\",\"path\":\"").append(a.path);
            sb.append("\",\"s\":"); num(sb, plan.seconds, 1);
            sb.append(",\"score\":"); str(sb, Auto.score(plan));
            sb.append(",\"warn\":"); str(sb, plan.warning);
            sb.append('}');
            comma = ",";
        }
        return sb.append("]}").toString();
    }

    /** What the robot makes of an auto (the page asks while it is drawn), null: not an auto. */
    public static String planJson(String start, String path) {
        Auto auto = Auto.read("draft", start, path);
        if (auto == null) return null;
        PathPlan plan = auto.plan();
        StringBuilder sb = new StringBuilder(4000);
        sb.append("{\"in\":"); num(sb, plan.length(), 0);
        sb.append(",\"s\":"); num(sb, plan.seconds, 1);
        sb.append(",\"score\":"); str(sb, Auto.score(plan));
        sb.append(",\"warn\":"); str(sb, plan.warning);
        sb.append(",\"note\":"); str(sb, plan.startNote);
        sb.append(",\"place\":"); str(sb, auto.placement());
        sb.append(",\"parts\":"); rows(sb, plan.parts().toArray(new double[0][]), 2);
        double[][] play = plan.play().toArray(new double[0][]);
        for (double[] p : play) p[3] = Math.toDegrees(p[3]);
        sb.append(",\"play\":"); rows(sb, play, 2);
        return sb.append('}').toString();
    }

    // ------------------------------------------------------------------ JSON helpers

    private static void spot(StringBuilder sb, FieldStart at) {
        if (at == null) { sb.append("null"); return; }
        sb.append("{\"x\":"); num(sb, at.x, 2);
        sb.append(",\"y\":"); num(sb, at.y, 2);
        sb.append(",\"h\":"); num(sb, Math.toDegrees(at.heading), 2);
        sb.append('}');
    }

    private static boolean finite(double v) { return !Double.isNaN(v) && !Double.isInfinite(v); }

    private static void num(StringBuilder sb, double v, int decimals) {
        if (!finite(v)) { sb.append('0'); return; }
        double m = Math.pow(10, decimals);
        double r = Math.round(v * m) / m;
        if (r == Math.rint(r) && Math.abs(r) < 1e15) sb.append((long) r);
        else sb.append(r);
    }

    private static void rows(StringBuilder sb, double[][] rows) { rows(sb, rows, 1); }

    private static void rows(StringBuilder sb, double[][] rows, int decimals) {
        sb.append('[');
        for (int i = 0; i < rows.length; i++) {
            sb.append(i > 0 ? ",[" : "[");
            for (int j = 0; j < rows[i].length; j++) {
                if (j > 0) sb.append(',');
                num(sb, rows[i][j], decimals);
            }
            sb.append(']');
        }
        sb.append(']');
    }

    private static void str(StringBuilder sb, String s) {
        sb.append('"');
        for (int i = 0; i < s.length(); i++) {
            char ch = s.charAt(i);
            if (ch == '"' || ch == '\\') sb.append('\\').append(ch);
            else if (ch < 0x20) sb.append(String.format(Locale.US, "\\u%04x", (int) ch));
            else sb.append(ch);
        }
        sb.append('"');
    }
}
