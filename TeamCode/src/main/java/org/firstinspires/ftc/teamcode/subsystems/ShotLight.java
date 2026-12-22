package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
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
 *   GREEN  - robot centre inside the shooting area. Aim is reported separately.
 *   RED    - robot centre outside the shooting area
 *   YELLOW - the robot doesn't know yet: no position (Odometry Setup not saved) or no mark yet
 *   all the colors in turn - after INIT, waiting for START
 *
 * With a field pose, START measures range to the selected cell. Without one, estimate
 * where the hive is from the team's own marks: gamepad 2 START at a spot a burst scored
 * from. Each mark is a line from the robot along the shooter's direction, with the hive on it.
 * The hive (x, y) and the scoring distance R are a least-squares fit of all marks, plus the
 * default distance SHOT_RANGE_IN with a small weight (SHOT_RANGE_PRIOR_WEIGHT):
 *   one mark: R = SHOT_RANGE_IN, the hive SHOT_RANGE_IN ahead of the mark;
 *   two or more marks from different angles: the lines cross at the hive, and R is measured.
 * The newest mark defines the middle of a +/-45 degree arc. Its range is independent
 * of the shooter aim. Simulated presets (SimShotDatabase) are whole areas for the planned speed.
 *
 * Frames: without a Limelight fix, positions are relative to where the robot stood at INIT, so a
 * saved mark is right only if the robot starts on the same spot (hold gamepad 2 START 1.5 s to
 * clear the marks after starting somewhere else). Once the Limelight puts the robot on the field,
 * marks taken then are in field coordinates and stay right from any start; while the robot is on
 * the field they are used in place of the start-spot marks.
 * Saved in FIRST/settings/33541_shot_spots.txt.
 *
 * With the speed following the distance (BurstController.followsDistance) the presets' green is every
 * spot some speed scores from, not one speed's area; red too where the battery can't give that speed.
 *
 * Gamepad 2 left stick click selects the simulated presets instead of marks. They use
 * a Limelight field fix, then a web-placed INIT, then the sim's hive-aligned INIT as fallback.
 */
public class ShotLight {

    public static final String FILE_NAME = "33541_shot_spots.txt";
    /** false = never touch the file (PC tests). */
    public static boolean persist = true;

    private final Servo light;
    /** {field (1) or start-spot (0) frame, x, y, heading rad, optional cell X and Y} */
    private final List<double[]> marks = new ArrayList<>();
    private double lastPos = -1;
    private String state = "";
    private double startDownT = Double.NaN;
    private boolean cleared = false;

    // the last fit
    private double hx, hy, range = Double.NaN;
    private int used = 0;
    private double spreadDeg = 0, facingDeg = 0;
    private double markAxis;
    private boolean measuredCell;
    private boolean green = false;
    private enum Guide { MARKS, START_SIDE, FAR_SIDE }
    private Guide guide = Guide.MARKS;
    private boolean blueAlliance;
    private ShotZone zone;

    public void toggleAlliance() { blueAlliance = !blueAlliance; }
    public void setBlueAlliance(boolean blue) { blueAlliance = blue; }
    public boolean isBlueAlliance() { return blueAlliance; }

    /** Auto: this hive cell, whatever gamepad 2 picked before (far: ShotZone.isFarCell). */
    public void select(boolean blue, boolean far) {
        blueAlliance = blue;
        guide = far ? Guide.FAR_SIDE : Guide.START_SIDE;
    }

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

    /**
     * Waits for START like waitForStart(), the light breathing through all its colors: red to violet and back in
     * LIGHT_BREATH_S. (The light can only change color, not brightness.) Yellow again at START.
     */
    public void breatheUntilStart(LinearOpMode opMode) { breatheUntilStart(opMode, () -> { }); }

    /** @param eachTime also done about 50 times a second while it waits */
    public void breatheUntilStart(LinearOpMode opMode, Runnable eachTime) {
        long start = System.nanoTime();
        while (opMode.opModeInInit()) {
            if (SHOT_LIGHT_ON && LIGHT_BREATH_S > 0) set(breath((System.nanoTime() - start) * 1e-9));
            eachTime.run();
            opMode.sleep(20);
        }
        set(LIGHT_YELLOW);
    }

    static double breath(double t) {
        return LIGHT_RED + (LIGHT_VIOLET - LIGHT_RED) * (1 - Math.cos(2 * Math.PI * t / LIGHT_BREATH_S)) / 2;
    }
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
        FieldStart start = FieldView.getStart();
        boolean field = loc.isOnField() || start != null;
        if (field) {
            double x = loc.getX(), y = loc.getY(), h = loc.getHeading();
            if (!loc.isOnField()) {
                x = start.fieldX(loc.getOdomX(), loc.getOdomY());
                y = start.fieldY(loc.getOdomX(), loc.getOdomY());
                h = loc.getOdomHeading() + start.heading;
            }
            markField(x, y, h);
        } else {
            marks.add(new double[]{0, loc.getOdomX(), loc.getOdomY(), loc.getOdomHeading()});
        }
        save();
        fit(field);
        guide = Guide.MARKS;
        return String.format(Locale.US, "Shot spot %d saved (%s)", marks.size(), field ? "field" : "start spot");
    }

    void markField(double x, double y, double heading) {
        double side = blueAlliance ? -1 : 1;
        double cellX = side * (guide == Guide.FAR_SIDE ? -1 : 1) * SimShotDatabase.CELL_OFFSET_IN;
        double cellY = side * SimShotDatabase.RED_INIT_Y;
        if (guide == Guide.MARKS && fit(true) && measuredCell) {
            cellX = hx;
            cellY = hy;
        }
        marks.add(new double[]{1, x, y, heading, cellX, cellY});
    }

    /**
     * Where the robot stands from the selected preset cell: {inches from its opening, degrees off the
     * way it faces}, or null (no position, or marked spots selected).
     */
    public double[] spot(Localizer loc) {
        if (guide == Guide.MARKS || !loc.hasPose()) return null;
        boolean fixed = loc.isOnField();
        double[] p = fieldPose(fixed ? loc.getX() : loc.getOdomX(), fixed ? loc.getY() : loc.getOdomY(),
                fixed ? loc.getHeading() : loc.getOdomHeading(), fixed, FieldView.getStart());
        return spot(p[0], p[1]);
    }

    double[] spot(double fieldX, double fieldY) {
        double side = blueAlliance ? -1 : 1;
        double cellX = side * (guide == Guide.FAR_SIDE ? -1 : 1) * SimShotDatabase.CELL_OFFSET_IN;
        double dx = fieldX - cellX, dy = fieldY - side * SimShotDatabase.RED_INIT_Y;
        return new double[]{Math.hypot(dx, dy), Math.toDegrees(wrap(Math.atan2(dy, dx) - (cellX > 0 ? 0 : Math.PI)))};
    }

    /**
     * Auto aim: {how far to turn so the shot goes at the cell's middle (rad, + = left), how fast that
     * changes while the robot drives (rad/s)}, or null (no position, or no marks in marks mode).
     */
    public double[] aim(Localizer loc) {
        if (!loc.hasPose()) return null;
        boolean fixed = loc.isOnField();
        FieldStart start = FieldView.getStart();
        if (guide != Guide.MARKS) return presetAim(fieldPose(fixed ? loc.getX() : loc.getOdomX(),
                fixed ? loc.getY() : loc.getOdomY(), fixed ? loc.getHeading() : loc.getOdomHeading(), fixed, start),
                loc.getVx(), loc.getVy());
        boolean field = (fixed || start != null) && count(true) > 0;
        if (!fit(field)) return null;
        double[] p = marksPose(loc, start, field);
        return aim(p, field ? hx : loc.toFieldX(hx, hy), field ? hy : loc.toFieldY(hx, hy), facingDeg,
                AIM_EXIT_RIGHT_IN - refLeft(), loc.getVx(), loc.getVy());   // marks are in the tracked point's frame
    }

    /** At the preset cell from this field pose; vx, vy = the robot's speed forward and left (in/s). */
    double[] presetAim(double[] pose, double vx, double vy) {
        double side = blueAlliance ? -1 : 1;
        return aim(pose, side * (guide == Guide.FAR_SIDE ? -1 : 1) * SimShotDatabase.CELL_OFFSET_IN,
                side * SimShotDatabase.RED_INIT_Y, SHOOTER_FACING_DEG, AIM_EXIT_RIGHT_IN, vx, vy);
    }

    private static double[] aim(double[] pose, double x, double y, double facing, double exitRight, double vx, double vy) {
        double dx = x - pose[0], dy = y - pose[1], r = Math.hypot(dx, dy);
        if (r < 6) return null;                              // on top of it: no way to face
        double there = Math.atan2(dy, dx) - pose[2];         // the cell's direction from the robot's front
        return new double[]{wrap(there - Math.toRadians(facing) + Math.asin(exitRight / r)),
                (vx * Math.sin(there) - vy * Math.cos(there)) / r};
    }

    /** {x, y, heading} in the frame the marks are in. */
    private static double[] marksPose(Localizer loc, FieldStart start, boolean field) {
        if (!field || loc.isOnField()) return new double[]{loc.getX(), loc.getY(), loc.getHeading()};
        return new double[]{start.fieldX(loc.getOdomX(), loc.getOdomY()), start.fieldY(loc.getOdomX(), loc.getOdomY()),
                loc.getOdomHeading() + start.heading};
    }

    /** How far ahead / left of the point the odometry tracks the shot tables' point is (in). */
    private static double refAhead() { return moved(ODO_SIDEWAYS_AHEAD_MM - SHOT_REF_SIDEWAYS_AHEAD_MM); }
    private static double refLeft() { return moved(ODO_FORWARD_LEFT_MM - SHOT_REF_FORWARD_LEFT_MM); }
    /** More than 3 in is not another turning point but a pod that was moved: then take the turning point itself. */
    private static double moved(double mm) { return Math.abs(mm) > 76 ? 0 : mm / 25.4; }

    /**
     * {x, y, heading} on the field of the shot tables' point (SHOT_REF_*), from a Limelight pose, or from
     * odometry and where INIT was.
     */
    double[] fieldPose(double x, double y, double heading, boolean fieldFix, FieldStart start) {
        if (fieldFix) return new double[]{x, y, heading};
        // Turning swings the tables' point round the tracked one; at INIT both start from the same spot.
        double c = Math.cos(heading), s = Math.sin(heading), ahead = refAhead(), left = refLeft();
        x += ahead * c - left * s - ahead;
        y += ahead * s + left * c - left;
        if (start != null) return new double[]{start.fieldX(x, y), start.fieldY(x, y), heading + start.heading};
        // Place the whole run in FTC coordinates, even with only the simulator start.
        double side = blueAlliance ? -1 : 1;
        return new double[]{side * (SimShotDatabase.RED_INIT_X - x), side * (SimShotDatabase.RED_INIT_Y - y),
                blueAlliance ? heading : heading + Math.PI};
    }

    /**
     * Every loop: the colour for where the robot is now. startRpm = pollen 1's planned speed;
     * byDistance = it follows the distance; shortRpm = how much of it this battery can't give.
     */
    public void update(Localizer loc, double startRpm, boolean byDistance, double shortRpm) {
        green = false;
        zone = null;
        if (!SHOT_LIGHT_ON) { set(LIGHT_OFF); state = "off (SHOT_LIGHT_ON = false)"; return; }
        if (!loc.hasPose()) { set(LIGHT_YELLOW); state = "YELLOW: no position (check Pinpoint and Odometry Setup)"; return; }
        if (guide != Guide.MARKS) {
            boolean fixed = loc.isOnField();
            if (byDistance) updateAnySpeed(startRpm, shortRpm, fixed ? loc.getX() : loc.getOdomX(),
                    fixed ? loc.getY() : loc.getOdomY(), fixed ? loc.getHeading() : loc.getOdomHeading(), fixed, FieldView.getStart());
            else updatePreset(startRpm, fixed ? loc.getX() : loc.getOdomX(), fixed ? loc.getY() : loc.getOdomY(),
                    fixed ? loc.getHeading() : loc.getOdomHeading(), fixed, FieldView.getStart());
            return;
        }
        FieldStart start = FieldView.getStart();
        boolean field = (loc.isOnField() || start != null) && count(true) > 0;
        if (!fit(field)) {
            set(LIGHT_YELLOW);
            state = "YELLOW: no marks | GP2 START to mark, left stick click for sim presets";
            return;
        }
        double[] p = marksPose(loc, start, field);
        if (field) updateFieldMark(p[0], p[1], p[2]);
        else show("marked", markedZone(p[0], p[1], p[2], loc.toFieldX(hx, hy), loc.toFieldY(hx, hy),
                loc.toFieldHeading(markAxis), loc.isOnField()));
    }

    void updateFieldMark(double x, double y, double heading) {
        show("marked", markedZone(x, y, heading, hx, hy, markAxis, true));
    }

    private ShotZone markedZone(double x, double y, double heading, double cx, double cy, double axis, boolean field) {
        return new ShotZone(x, y, heading, Math.toRadians(facingDeg), cx, cy, range, SHOT_LIGHT_DIST_IN,
                axis, Math.toRadians(SHOT_ZONE_HALF_ANGLE_DEG), field);
    }

    void updatePreset(double rpm, double x, double y, double heading, boolean fieldFix, FieldStart start) {
        String name = presetName(fieldFix, start);
        double[] speeds = SimShotDatabase.RPM;
        int closest = -1;
        double bestDifference = Double.POSITIVE_INFINITY;
        for (int i = 0; i < speeds.length; i++) {
            double difference = Math.abs(rpm - speeds[i]);
            if (difference <= SimShotDatabase.RPM_STEP && difference < bestDifference) {
                closest = i;
                bestDifference = difference;
            }
        }
        if (closest < 0) {
            green = false;
            zone = null;
            set(LIGHT_YELLOW);
            state = "YELLOW: " + name + (Double.isNaN(rpm) ? " | select A or Y"
                    : String.format(Locale.US, " | no good spot at %.0f rpm (there are at %.0f-%.0f)",
                            rpm, speeds[0], speeds[speeds.length - 1]));
            return;
        }
        int table = 2 * closest + (guide == Guide.FAR_SIDE ? 1 : 0);
        show(name + String.format(Locale.US, " %.0f rpm", speeds[closest]), presetZone(
                fieldPose(x, y, heading, fieldFix, start), SimShotDatabase.ARCS[table], SimShotDatabase.SPOTS[table]));
    }

    /** The speed follows the distance: green wherever some speed scores, and the battery gives it. */
    void updateAnySpeed(double rpm, double shortRpm, double x, double y, double heading, boolean fieldFix, FieldStart start) {
        int cell = guide == Guide.FAR_SIDE ? 1 : 0;
        show(presetName(fieldFix, start) + String.format(Locale.US, " %.0f rpm for here", rpm), presetZone(
                fieldPose(x, y, heading, fieldFix, start), SimShotDatabase.ANY_ARCS[cell], SimShotDatabase.ANY_SPOTS[cell]));
        if (green && shortRpm > SHOT_LIGHT_SHORT_RPM) {
            green = false;
            set(LIGHT_RED);
            state = String.format(Locale.US, "RED: this battery is %.0f rpm short of the %.0f rpm needed here | easier at %.0f in (now %.0f)",
                    shortRpm, rpm, zone.radius, zone.distance);
        }
    }

    private String presetName(boolean fieldFix, FieldStart start) {
        return (blueAlliance ? "blue " : "red ") + (guide == Guide.FAR_SIDE ? "far-side" : "start-side") + " | "
                + (fieldFix ? "Limelight" : start != null ? "web INIT" : "sim INIT");
    }

    private ShotZone presetZone(double[] pose, double[][] arcs, double[][] spots) {
        double side = blueAlliance ? -1 : 1, cellX = side * (guide == Guide.FAR_SIDE ? -1 : 1) * SimShotDatabase.CELL_OFFSET_IN;
        return new ShotZone(pose[0], pose[1], pose[2], Math.toRadians(SHOOTER_FACING_DEG),
                cellX, side * SimShotDatabase.RED_INIT_Y, cellX > 0 ? 0 : Math.PI, true, arcs, spots);
    }

    private void show(String name, ShotZone current) {
        zone = current;
        double turn = Math.toDegrees(zone.turn);
        green = zone.inZone;
        set(green ? LIGHT_GREEN : LIGHT_RED);
        state = String.format(Locale.US,
                "%s: %s | %s | range %.1f in (%.1f-%.1f), approach %+.0f deg, %s %+.0f deg",
                green ? "GREEN" : "RED", name, green ? "IN ZONE" : "OUTSIDE",
                zone.distance, zone.low, zone.high, Math.toDegrees(zone.approach),
                Math.abs(turn) <= SHOT_LIGHT_ANGLE_DEG ? "aligned" : "turn", turn);
    }

    public void publishView(boolean shooterOn) {
        String color = !SHOT_LIGHT_ON ? "off" : green ? "green" : zone == null ? "yellow" : "red";
        FieldView.setShot(color, describeStatus(), shooterOn, zone);
    }

    /** One line for the Driver Station. */
    public String describe() {
        // The web page gets the same point and heading as numbers in the zone.
        return describeStatus() + (zone == null ? "" : zone.arcs == null
                ? String.format(Locale.US, " | mark (%.1f, %.1f)", zone.pointX, zone.pointY)
                : String.format(Locale.US, " | best spot near you (%.1f, %.1f), about %.1f of 4 go in",
                        zone.pointX, zone.pointY, zone.expected));
    }

    private String describeStatus() {
        String back = facingDeg != SHOOTER_FACING_DEG ? " | the marks say the shooter fires the other way: SHOOTER_FACING_DEG + 180?" : "";
        String fitInfo = guide != Guide.MARKS || measuredCell || Double.isNaN(range) ? "" : String.format(Locale.US, " | hive %.0f in away when it scores (%s)%s",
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

    boolean fit(boolean field) {
        List<double[]> pts = new ArrayList<>();
        double[] latest = null;
        for (double[] m : marks) if ((m[0] > 0) == field) {
            latest = m;
            pts.add(new double[]{m[1], m[2], m[3]});
        }
        used = pts.size();
        if (used == 0) { range = Double.NaN; return false; }
        facingDeg = SHOOTER_FACING_DEG;
        measuredCell = latest.length == 6;
        if (measuredCell) {
            hx = latest[4];
            hy = latest[5];
            range = Math.hypot(latest[1] - hx, latest[2] - hy);
            markAxis = Math.atan2(latest[2] - hy, latest[1] - hx);
            return range > SHOT_LIGHT_DIST_IN;
        }
        double[] s = solve(pts, SHOT_RANGE_IN, SHOT_RANGE_PRIOR_WEIGHT, Math.toRadians(facingDeg));
        if (used >= 2 && s[2] < 0) {                      // the marks say the shooter points the other way
            facingDeg = SHOOTER_FACING_DEG + 180;
            s = solve(pts, SHOT_RANGE_IN, SHOT_RANGE_PRIOR_WEIGHT, Math.toRadians(facingDeg));
        }
        hx = s[0]; hy = s[1]; range = s[2]; spreadDeg = Math.toDegrees(s[3]);
        markAxis = Math.atan2(latest[2] - hy, latest[1] - hx);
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
                if (q.length != 4 && q.length != 6) continue;
                if (!(q[0].equals("field") || q[0].equals("start"))) continue;
                try {
                    double x = Double.parseDouble(q[1]), y = Double.parseDouble(q[2]), h = Double.parseDouble(q[3]);
                    if (Double.isNaN(x + y + h) || Double.isInfinite(x + y + h)) continue;
                    if (q.length == 6) {
                        double cx = Double.parseDouble(q[4]), cy = Double.parseDouble(q[5]);
                        if (q[0].equals("field") && Double.isFinite(cx + cy))
                            marks.add(new double[]{1, x, y, Math.toRadians(h), cx, cy});
                    } else marks.add(new double[]{q[0].equals("field") ? 1 : 0, x, y, Math.toRadians(h)});
                } catch (NumberFormatException ignored) { }
            }
        } catch (RuntimeException ignored) { }
    }

    private void save() {
        if (!persist) return;
        StringBuilder sb = new StringBuilder("# 33541 shot spots: frame (field / start), x in, y in, heading deg\n");
        for (double[] m : marks) {
            sb.append(String.format(Locale.US, "%s,%.2f,%.2f,%.2f", m[0] > 0 ? "field" : "start", m[1], m[2], Math.toDegrees(m[3])));
            if (m.length == 6) sb.append(String.format(Locale.US, ",%.2f,%.2f", m[4], m[5]));
            sb.append('\n');
        }
        try {
            ReadWriteFile.writeFile(file(), sb.toString());
        } catch (RuntimeException ignored) { }
    }
}
