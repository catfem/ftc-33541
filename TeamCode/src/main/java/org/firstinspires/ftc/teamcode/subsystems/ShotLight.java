package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.web.FieldStart;
import org.firstinspires.ftc.teamcode.web.FieldView;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Shot light: a goBILDA RGB Indicator Light on a servo port, configured as a servo named "rgb"
 * (SHOT_LIGHT_NAME). Missing from the configuration = no light, nothing else changes.
 *
 *   GREEN  - from here a burst can go in: the right distance from the hive and facing it
 *   RED    - from here it can't
 *   YELLOW - the robot doesn't know yet: no position (Odometry Setup not saved) or no mark yet
 *
 * Where the hive is comes from the team's own marks: gamepad 2 START at a spot a burst scored
 * from. Each mark is a line from the robot along the shooter's direction, with the hive on it.
 * The hive (x, y) and the scoring distance R are a least-squares fit of all marks, plus the
 * default distance SHOT_RANGE_IN with a small weight (SHOT_RANGE_PRIOR_WEIGHT):
 *   one mark: R = SHOT_RANGE_IN, the hive SHOT_RANGE_IN ahead of the mark;
 *   two or more marks from different angles: the lines cross at the hive, and R is measured.
 * Green = |distance - R| <= SHOT_LIGHT_DIST_IN and the shooter points within SHOT_LIGHT_ANGLE_DEG
 * of the hive. The distance band is from the simulator (the robot's own burst code, the 19 Dec
 * landing scatter, 100 rpm = 2.26 in of landing distance at the 68 deg launch). The angle band is
 * the cell's half width (10 in) less the pollen's radius and a scatter margin, at R.
 *
 * The aims are NOT used: the window and the trims are corrections that make pollen land in from
 * the team's usual spot, so a new aim does not mean a new distance.
 *
 * Frames: without a Limelight fix, positions are relative to where the robot stood at INIT, so a
 * saved mark is right only if the robot starts on the same spot (hold gamepad 2 START 1.5 s to
 * clear the marks after starting somewhere else). Once the Limelight puts the robot on the field,
 * marks taken then are in field coordinates and stay right from any start; while the robot is on
 * the field they are used in place of the start-spot marks.
 * Saved in FIRST/settings/33541_shot_spots.txt.
 *
 * Gamepad 2 left stick click selects a simulated point instead of marks. Those points use
 * a Limelight field fix, then a web-placed INIT, then the sim's hive-aligned INIT as fallback.
 */
public class ShotLight {

    public static final String FILE_NAME = "33541_shot_spots.txt";
    /** false = never touch the file (PC tests). */
    public static boolean persist = true;

    private final Servo light;
    /** {field (1) or start-spot (0) frame, x, y, heading rad} */
    private final List<double[]> marks = new ArrayList<>();
    private double lastPos = -1;
    private String state = "";
    private double startDownT = Double.NaN;
    private boolean cleared = false;

    // the last fit
    private double hx, hy, range = Double.NaN;
    private int used = 0;
    private double spreadDeg = 0, facingDeg = 0;
    // the last check
    private double offIn = Double.NaN, errDeg = Double.NaN;
    private boolean green = false;
    private enum Guide { MARKS, START_SIDE, FAR_SIDE }
    private Guide guide = Guide.MARKS;
    private boolean blueAlliance;
    private FieldView.ShotZone zone;

    public void toggleAlliance() { blueAlliance = !blueAlliance; }

    public void nextGuide() {
        switch (guide) {
            case MARKS: guide = Guide.START_SIDE; break;
            case START_SIDE: guide = Guide.FAR_SIDE; break;
            case FAR_SIDE: guide = marks.isEmpty() ? Guide.START_SIDE : Guide.MARKS; break;
        }
    }

    public ShotLight(HardwareMap hw) {
        Servo s = null;
        try {
            s = hw.tryGet(Servo.class, SHOT_LIGHT_NAME);
        } catch (RuntimeException ignored) { }
        light = s;
        load();
        if (marks.isEmpty()) guide = Guide.START_SIDE;
        set(LIGHT_YELLOW);
    }

    public boolean isAvailable() { return light != null; }
    public int getMarkCount() { return marks.size(); }
    public boolean isGreen() { return green; }

    /**
     * Gamepad 2 START, every loop. Tap: this spot scored, add a mark. Hold 1.5 s: clear all marks.
     * Returns a message for the telemetry and the log, or null.
     */
    public String button(boolean start, double now, Localizer loc) {
        String msg = null;
        if (start && Double.isNaN(startDownT)) { startDownT = now; cleared = false; }
        if (start && !cleared && now - startDownT >= SHOT_LIGHT_CLEAR_HOLD_S) {
            marks.clear();
            if (guide == Guide.MARKS) guide = Guide.START_SIDE;
            save();
            cleared = true;
            msg = "Shot spots cleared";
        }
        if (!start && !Double.isNaN(startDownT)) {
            if (!cleared) msg = mark(loc);
            startDownT = Double.NaN;
        }
        return msg;
    }

    /** This spot scored: one more mark (where the robot is and which way the shooter points). */
    public String mark(Localizer loc) {
        if (!loc.hasPose()) return "No mark: no position (save the Odometry Setup first)";
        boolean field = loc.isOnField();
        marks.add(new double[]{field ? 1 : 0,
                field ? loc.getX() : loc.getOdomX(),
                field ? loc.getY() : loc.getOdomY(),
                field ? loc.getHeading() : loc.getOdomHeading()});
        save();
        fit(field);
        guide = Guide.MARKS;
        return String.format(Locale.US, "Shot spot %d saved (%s)", marks.size(), field ? "field" : "start spot");
    }

    /** Every loop: the colour for where the robot is now. */
    public void update(Localizer loc, double startRpm) {
        green = false;
        zone = null;
        offIn = errDeg = Double.NaN;
        if (!SHOT_LIGHT_ON) { set(LIGHT_OFF); state = "off (SHOT_LIGHT_ON = false)"; return; }
        if (!loc.hasPose()) { set(LIGHT_YELLOW); state = "YELLOW: no position (check Pinpoint and Odometry Setup)"; return; }
        if (guide != Guide.MARKS) {
            boolean fixed = loc.isOnField();
            updatePreset(startRpm, fixed ? loc.getX() : loc.getOdomX(), fixed ? loc.getY() : loc.getOdomY(),
                    fixed ? loc.getHeading() : loc.getOdomHeading(), fixed, FieldView.getStart());
            return;
        }
        boolean field = loc.isOnField() && count(true) > 0;
        if (!fit(field)) {
            set(LIGHT_YELLOW);
            state = "YELLOW: no marks | GP2 START to mark, left stick click for sim presets";
            return;
        }
        double x = field ? loc.getX() : loc.getOdomX();
        double y = field ? loc.getY() : loc.getOdomY();
        double h = field ? loc.getHeading() : loc.getOdomHeading();
        zone = new FieldView.ShotZone(field ? hx : loc.toFieldX(hx, hy),
                field ? hy : loc.toFieldY(hx, hy), Math.abs(range), SHOT_LIGHT_DIST_IN, 0, 180, loc.isOnField());
        double[] c = check(hx, hy, range, x, y, h, Math.toRadians(facingDeg));
        offIn = c[0];
        errDeg = Math.toDegrees(c[1]);
        green = Math.abs(offIn) <= SHOT_LIGHT_DIST_IN && Math.abs(errDeg) <= SHOT_LIGHT_ANGLE_DEG;
        set(green ? LIGHT_GREEN : LIGHT_RED);
        state = String.format(Locale.US, "%s: %.1f in %s, %.0f deg %s",
                green ? "GREEN" : "RED", Math.abs(offIn), offIn > 0 ? "too far" : "too close",
                Math.abs(errDeg), errDeg > 0 ? "turn left" : "turn right");
    }

    void updatePreset(double rpm, double x, double y, double heading, boolean fieldFix, FieldStart start) {
        boolean startSide = guide == Guide.START_SIDE;
        String reference = fieldFix ? "Limelight" : start != null ? "web INIT" : "sim INIT";
        String name = (blueAlliance ? "blue " : "red ") + (startSide ? "start-side" : "far-side") + " | " + reference;
        double[] closest = null;
        double bestDifference = Double.POSITIVE_INFINITY;
        for (double[] point : SimShotDatabase.POINTS) {
            double difference = Math.abs(rpm - point[0]);
            if (difference <= 50 && difference < bestDifference) {
                closest = point;
                bestDifference = difference;
            }
        }
        if (closest == null) {
            green = false;
            set(LIGHT_YELLOW);
            state = "YELLOW: " + name + (Double.isNaN(rpm) ? " | select A or Y"
                    : String.format(Locale.US, " | no sim preset at %.0f rpm", rpm));
            return;
        }
        // Work in the simulated INIT frame. The cell stays fixed when the web start changes.
        double cellX = SimShotDatabase.RED_INIT_X + (startSide ? -1 : 1) * SimShotDatabase.CELL_OFFSET_IN;
        double radius = Math.abs(cellX - closest[startSide ? 1 : 2]);
        double axis = startSide ? Math.PI : 0;
        if (!fieldFix && start != null) {
            double fieldX = start.fieldX(x, y);
            y = start.fieldY(x, y);
            x = fieldX;
            heading += start.heading;
        }
        if (fieldFix || start != null) {
            // Red's reference start faces FTC -X. Blue's is rotated 180 degrees about field centre.
            double side = blueAlliance ? -1 : 1;
            zone = new FieldView.ShotZone(side * (SimShotDatabase.RED_INIT_X - cellX),
                    side * SimShotDatabase.RED_INIT_Y, radius, SHOT_LIGHT_DIST_IN,
                    blueAlliance ? axis : axis + Math.PI, SHOT_ZONE_HALF_ANGLE_DEG, true);
            x = SimShotDatabase.RED_INIT_X - side * x;
            y = SimShotDatabase.RED_INIT_Y - side * y;
            if (!blueAlliance) heading -= Math.PI;
        } else {
            zone = new FieldView.ShotZone(cellX, 0, radius, SHOT_LIGHT_DIST_IN,
                    axis, SHOT_ZONE_HALF_ANGLE_DEG, false);
        }
        double bearing = Math.atan2(-y, cellX - x);
        double approach = Math.toDegrees(wrap(bearing - (startSide ? 0 : Math.PI)));
        double turn = Math.toDegrees(wrap(bearing - heading - Math.toRadians(SHOOTER_FACING_DEG)));
        double distance = Math.hypot(cellX - x, y);
        boolean inZone = Math.abs(distance - radius) <= SHOT_LIGHT_DIST_IN
                && Math.abs(approach) <= SHOT_ZONE_HALF_ANGLE_DEG;
        green = inZone && Math.abs(turn) <= SHOT_LIGHT_ANGLE_DEG;
        set(green ? LIGHT_GREEN : LIGHT_RED);
        state = String.format(Locale.US,
                "%s: %s %.0f rpm | %s | range %.1f (%.1f-%.1f in), arc %+.0f (limit %.0f), turn %+.0f deg",
                green ? "GREEN" : "RED", name, closest[0], inZone ? "IN ZONE" : "OUTSIDE",
                distance, radius - SHOT_LIGHT_DIST_IN, radius + SHOT_LIGHT_DIST_IN,
                approach, SHOT_ZONE_HALF_ANGLE_DEG, turn);
    }

    public void publishView(boolean shooterOn) {
        String color = !SHOT_LIGHT_ON ? "off" : green ? "green" : zone == null ? "yellow" : "red";
        FieldView.setShot(color, describe(), shooterOn, zone);
    }

    /** One line for the Driver Station. */
    public String describe() {
        String back = facingDeg != SHOOTER_FACING_DEG ? " | the marks say the shooter fires the other way: SHOOTER_FACING_DEG + 180?" : "";
        String fitInfo = guide != Guide.MARKS || Double.isNaN(range) ? "" : String.format(Locale.US, " | hive %.0f in away when it scores (%s)%s",
                range, used >= 2 && spreadDeg >= SHOT_LIGHT_MIN_SPREAD_DEG
                        ? String.format(Locale.US, "%d marks, %.0f deg apart", used, spreadDeg)
                        : used + (used == 1 ? " mark" : " marks") + ", default distance", back);
        return (light == null ? "(no \"" + SHOT_LIGHT_NAME + "\" light) " : "") + state + fitInfo;
    }

    // ------------------------------------------------------------------ the math

    private int count(boolean field) {
        int n = 0;
        for (double[] m : marks) if ((m[0] > 0) == field) n++;
        return n;
    }

    private boolean fit(boolean field) {
        List<double[]> pts = new ArrayList<>();
        for (double[] m : marks) if ((m[0] > 0) == field) pts.add(new double[]{m[1], m[2], m[3]});
        used = pts.size();
        if (used == 0) { range = Double.NaN; return false; }
        facingDeg = SHOOTER_FACING_DEG;
        double[] s = solve(pts, SHOT_RANGE_IN, SHOT_RANGE_PRIOR_WEIGHT, Math.toRadians(facingDeg));
        if (used >= 2 && s[2] < 0) {                      // the marks say the shooter points the other way
            facingDeg = SHOOTER_FACING_DEG + 180;
            s = solve(pts, SHOT_RANGE_IN, SHOT_RANGE_PRIOR_WEIGHT, Math.toRadians(facingDeg));
        }
        hx = s[0]; hy = s[1]; range = s[2]; spreadDeg = Math.toDegrees(s[3]);
        return !Double.isNaN(range);
    }

    /**
     * The hive from the marks {x, y, heading}: least squares of H - R u_i = P_i (u_i = the shooter's
     * direction at mark i) and w R = w R0. Returns {Hx, Hy, R, spread of the directions (rad)}.
     * R < 0 = the marks say the shooter points the other way (fit() then solves again turned 180).
     */
    public static double[] solve(List<double[]> pts, double r0, double w, double facing) {
        // normal equations for (Hx, Hy, R)
        double a00 = 0, a01 = 0, a02 = 0, a11 = 0, a12 = 0, a22 = w * w, b0 = 0, b1 = 0, b2 = w * w * r0;
        double minA = Double.POSITIVE_INFINITY, maxA = Double.NEGATIVE_INFINITY, a0 = Double.NaN;
        for (double[] p : pts) {
            double a = p[2] + facing, ux = Math.cos(a), uy = Math.sin(a);
            a00 += 1; a11 += 1; a02 -= ux; a12 -= uy; a22 += ux * ux + uy * uy;
            b0 += p[0]; b1 += p[1]; b2 -= ux * p[0] + uy * p[1];
            if (Double.isNaN(a0)) a0 = a;
            double d = wrap(a - a0);                       // spread around the first mark's direction
            minA = Math.min(minA, d); maxA = Math.max(maxA, d);
        }
        double[][] m = {{a00, a01, a02, b0}, {a01, a11, a12, b1}, {a02, a12, a22, b2}};
        for (int c = 0; c < 3; c++) {                       // Gauss-Jordan, partial pivoting
            int piv = c;
            for (int r = c + 1; r < 3; r++) if (Math.abs(m[r][c]) > Math.abs(m[piv][c])) piv = r;
            double[] t = m[c]; m[c] = m[piv]; m[piv] = t;
            double d = m[c][c];
            if (Math.abs(d) < 1e-12) return new double[]{Double.NaN, Double.NaN, Double.NaN, 0};
            for (int k = c; k < 4; k++) m[c][k] /= d;
            for (int r = 0; r < 3; r++) {
                if (r == c) continue;
                double f = m[r][c];
                for (int k = c; k < 4; k++) m[r][k] -= f * m[c][k];
            }
        }
        return new double[]{m[0][3], m[1][3], m[2][3], maxA - minA};
    }

    /**
     * From (x, y, heading), the hive at (hx, hy) scoring from distance r: returns {distance - |r|
     * (in, + = too far), the hive's direction minus the shooter's (rad, + = the hive is to the left)}.
     */
    public static double[] check(double hx, double hy, double r, double x, double y, double heading, double facing) {
        double dx = hx - x, dy = hy - y;
        return new double[]{Math.hypot(dx, dy) - Math.abs(r), wrap(Math.atan2(dy, dx) - heading - facing)};
    }

    private static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    private void set(double pos) {
        if (light == null || pos == lastPos) return;
        light.setPosition(pos);
        lastPos = pos;
    }

    // ------------------------------------------------------------------ the file

    private static File file() {
        return AppUtil.getInstance().getSettingsFile(FILE_NAME);
    }

    private void load() {
        marks.clear();
        if (!persist) return;
        try {
            File f = file();
            if (!f.exists()) return;
            for (String line : ReadWriteFile.readFile(f).split("\n")) {
                String[] q = line.trim().split(",");
                if (q.length != 4 || !(q[0].equals("field") || q[0].equals("start"))) continue;
                try {
                    double x = Double.parseDouble(q[1]), y = Double.parseDouble(q[2]), h = Double.parseDouble(q[3]);
                    if (Double.isNaN(x + y + h) || Double.isInfinite(x + y + h)) continue;
                    marks.add(new double[]{q[0].equals("field") ? 1 : 0, x, y, Math.toRadians(h)});
                } catch (NumberFormatException ignored) { }
            }
        } catch (RuntimeException ignored) { }
    }

    private void save() {
        if (!persist) return;
        StringBuilder sb = new StringBuilder("# 33541 shot spots: frame (field / start), x in, y in, heading deg\n");
        for (double[] m : marks)
            sb.append(String.format(Locale.US, "%s,%.2f,%.2f,%.2f\n", m[0] > 0 ? "field" : "start", m[1], m[2], Math.toDegrees(m[3])));
        try {
            ReadWriteFile.writeFile(file(), sb.toString());
        } catch (RuntimeException ignored) { }
    }
}
