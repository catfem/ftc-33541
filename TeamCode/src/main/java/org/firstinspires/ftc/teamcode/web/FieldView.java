package org.firstinspires.ftc.teamcode.web;

import org.firstinspires.ftc.teamcode.control.PathPlan;
import org.firstinspires.ftc.teamcode.subsystems.ShotZone;
import org.firstinspires.ftc.teamcode.subsystems.SimShotDatabase;

import java.util.Locale;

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
    private static volatile FieldStart start;
    public static FieldStart getStart() { return start; }

    // The path drawn on the page. It starts at the INIT spot, so a new spot is a new plan.
    private static volatile String pathText;
    private static volatile PathPlan path;
    /** The path "33541 Auto: Drive Path" drives, null = none drawn or no INIT spot placed. */
    public static PathPlan getPath() { return path; }

    static synchronized void setStart(FieldStart value) {
        start = value;
        plan();
    }

    static synchronized void setPath(String text) {
        pathText = text;
        plan();
    }

    private static void plan() {
        path = start == null || pathText == null ? null : PathPlan.parse(pathText, start.x, start.y, start.heading);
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

    /** An OpMode started: the trail starts empty. */
    public static void begin(String name) {
        synchronized (lock) {
            run++;
            seq = 0;
            active = true;
            shotColor = null;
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
        String color, description;
        boolean enabled;
        ShotZone zone;
        synchronized (lock) {
            color = shotColor;
            description = shotText;
            enabled = shooterOn;
            zone = shotZone;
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
        FieldStart placement = start;
        sb.append(",\"start\":");
        if (placement == null) sb.append("null");
        else sb.append("{\"x\":").append(placement.x).append(",\"y\":").append(placement.y)
                .append(",\"h\":").append(placement.degrees).append('}');
        String drawn = pathText;
        PathPlan plan = path;
        if (drawn != null) {
            sb.append(",\"path\":{\"text\":"); str(sb, drawn);
            if (plan != null) {
                sb.append(",\"in\":"); num(sb, plan.length(), 0);
                sb.append(",\"s\":"); num(sb, plan.seconds, 1);
                sb.append(",\"warn\":"); str(sb, plan.warning);
            }
            sb.append('}');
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
                    sb.append(",\"arcs\":"); rows(sb, zone.arcs);
                    sb.append(",\"spots\":"); rows(sb, zone.spots);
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

    // ------------------------------------------------------------------ JSON helpers

    private static boolean finite(double v) { return !Double.isNaN(v) && !Double.isInfinite(v); }

    private static void num(StringBuilder sb, double v, int decimals) {
        if (!finite(v)) { sb.append('0'); return; }
        double m = Math.pow(10, decimals);
        double r = Math.round(v * m) / m;
        if (r == Math.rint(r) && Math.abs(r) < 1e15) sb.append((long) r);
        else sb.append(r);
    }

    private static void rows(StringBuilder sb, double[][] rows) {
        sb.append('[');
        for (int i = 0; i < rows.length; i++) {
            sb.append(i > 0 ? ",[" : "[");
            for (int j = 0; j < rows[i].length; j++) {
                if (j > 0) sb.append(',');
                num(sb, rows[i][j], 1);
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
