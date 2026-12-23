package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.web.FieldStart;
import org.firstinspires.ftc.teamcode.web.FieldView;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Can a burst score from where the robot stands? StatusLight shows it (and other things) on the RGB light:
 *
 *   GREEN  - robot centre inside the shooting area. Aim is reported separately.
 *   RED    - robot centre outside the shooting area
 *   YELLOW - the robot doesn't know: no position (Odometry Setup not saved), or no good spot at this speed
 *
 * The area is calculated (SimShotDatabase: the hive's real shape, the bounces and our shot; tools/physim/hive.cjs). With
 * the speed following the distance (BurstController.followsDistance) green is every spot some speed scores from, not one
 * speed's area; red too where the battery can't give that speed.
 *
 * The cell follows the robot: the one that opens to the half of the field it stands in, the only one it can score in from
 * there (23 Dec 2026: 10 of 23 bursts were shot from the other half with the start-side cell still picked, so the light, the
 * speed for the distance and auto aim were for the wrong cell). Gamepad 2 left stick click = the other cell, until the robot
 * drives over the middle; right stick click = red / blue. The robot's place comes
 * from a Limelight field fix, then a web-placed INIT, then the sim's hive-aligned INIT. (Until 23 Dec 2026 spots could be
 * marked by hand too; the calculated area replaced them.)
 */
public class ShotLight {

    private String state = "";
    private boolean green = false;
    /** The cell that is NOT up at the start of a match. */
    private boolean farSide;
    private boolean blueAlliance;
    private ShotZone zone;
    /** The half of the field (+1 / -1 = x) the cell was picked for, 0 = not yet. */
    private int half = 0;
    /** This far (in) over the middle the robot is in the other half. */
    private static final double OVER_MIDDLE_IN = 6;

    public void toggleAlliance() { blueAlliance = !blueAlliance; half = 0; }
    public void setBlueAlliance(boolean blue) { blueAlliance = blue; }
    public boolean isBlueAlliance() { return blueAlliance; }

    /** Auto: this hive cell, whatever gamepad 2 picked before (far: ShotZone.isFarCell). */
    public void select(boolean blue, boolean far) {
        blueAlliance = blue;
        farSide = far;
    }

    /** TeleOp, every loop before aim() and spot(): the cell that opens to the half the robot is in now. */
    public void followRobot(Localizer loc) {
        if (!loc.hasPose()) return;
        boolean fixed = loc.isOnField();
        followRobot(fieldPose(fixed ? loc.getX() : loc.getOdomX(), fixed ? loc.getY() : loc.getOdomY(),
                fixed ? loc.getHeading() : loc.getOdomHeading(), fixed, FieldView.getStart())[0]);
    }

    void followRobot(double fieldX) {
        int now = fieldX > OVER_MIDDLE_IN ? 1 : fieldX < -OVER_MIDDLE_IN ? -1 : half;
        if (now == half) return;                             // the driver's own pick stays while the robot is in this half
        half = now;
        farSide = ShotZone.isFarCell(blueAlliance, now);
    }

    /** Gamepad 2 left stick click: the other cell of the hive, until the robot drives into the other half. */
    public void nextCell() { farSide = !farSide; }
    boolean isFarSide() { return farSide; }

    public boolean isGreen() { return green; }
    public StatusLight.Sign getSign() {
        return !SHOT_LIGHT_ON ? StatusLight.Sign.OFF : zone == null ? StatusLight.Sign.UNKNOWN : green ? StatusLight.Sign.SHOOT : StatusLight.Sign.NO_SHOT;
    }

    /**
     * Where the robot stands from the selected cell: {inches from its opening, degrees off the
     * way it faces}, or null (no position). While it drives: where it would have to stand still for the same shot (ahead).
     */
    public double[] spot(Localizer loc) {
        if (!loc.hasPose()) return null;
        boolean fixed = loc.isOnField();
        double[] p = ahead(fieldPose(fixed ? loc.getX() : loc.getOdomX(), fixed ? loc.getY() : loc.getOdomY(),
                fixed ? loc.getHeading() : loc.getOdomHeading(), fixed, FieldView.getStart()), loc.getVx(), loc.getVy(), cellX(), cellY());
        return spot(p[0], p[1]);
    }

    private double cellX() { return (blueAlliance ? -1 : 1) * (farSide ? -1 : 1) * SimShotDatabase.CELL_OFFSET_IN; }
    private double cellY() { return (blueAlliance ? -1 : 1) * SimShotDatabase.RED_INIT_Y; }

    /**
     * SHOOTING WHILE DRIVING: a pollen keeps the robot's speed, so in its 0.5-0.75 s of flight it drifts that far from where it
     * was aimed (30 in/s sideways: ~18 in, past the hive). Returns the pose with that drift added: aimed and with the speed from
     * there, it goes in. The drift is as long as the flight sideways, SHOT_LEAD_TOWARD of that toward or away (it comes down
     * steeply; tools/physim's flights from a moving robot). Below SHOT_LEAD_FROM_IPS nothing, all of it from twice that:
     * the hold's small corrections must not swing the robot. Never as if closer than SHOT_LEAD_CLOSEST_IN: the speeds there are
     * for a steep shot, and driving at the hive makes it flatter. vx, vy = its speed forward and left (in/s).
     */
    static double[] ahead(double[] pose, double vx, double vy, double x, double y) {
        double dx = x - pose[0], dy = y - pose[1], r = Math.hypot(dx, dy), speed = Math.hypot(vx, vy);
        if (r < 6 || !(speed > SHOT_LEAD_FROM_IPS)) return pose;
        double c = Math.cos(pose[2]), s = Math.sin(pose[2]), fx = vx * c - vy * s, fy = vx * s + vy * c;
        double t = (0.5 + 0.012 * Math.max(0, Math.min(r, 74) - 40)) * Math.min(1, speed / SHOT_LEAD_FROM_IPS - 1);
        double toward = Math.min(SHOT_LEAD_TOWARD * t * (fx * dx + fy * dy) / r, Math.max(0, r - SHOT_LEAD_CLOSEST_IN)), left = t * (fy * dx - fx * dy) / r;
        double most = Math.min(1, SHOT_LEAD_MAX_IN / Math.hypot(toward, left));
        return new double[]{pose[0] + most * (toward * dx - left * dy) / r, pose[1] + most * (toward * dy + left * dx) / r, pose[2]};
    }

    double[] spot(double fieldX, double fieldY) {
        double cellX = cellX(), dx = fieldX - cellX, dy = fieldY - cellY();
        return new double[]{Math.hypot(dx, dy), Math.toDegrees(wrap(Math.atan2(dy, dx) - (cellX > 0 ? 0 : Math.PI)))};
    }

    /**
     * Auto aim: {how far to turn so the shot goes at the cell's middle (rad, + = left), how fast that
     * changes while the robot drives (rad/s)}, or null (no position). While it drives it aims ahead (ahead): beside the cell.
     */
    public double[] aim(Localizer loc) {
        if (!loc.hasPose()) return null;
        boolean fixed = loc.isOnField();
        return presetAim(fieldPose(fixed ? loc.getX() : loc.getOdomX(), fixed ? loc.getY() : loc.getOdomY(),
                fixed ? loc.getHeading() : loc.getOdomHeading(), fixed, FieldView.getStart()), loc.getVx(), loc.getVy());
    }

    /** At the preset cell from this field pose; vx, vy = the robot's speed forward and left (in/s). */
    double[] presetAim(double[] pose, double vx, double vy) {
        return aim(ahead(pose, vx, vy, cellX(), cellY()), cellX(), cellY(), SHOOTER_FACING_DEG, AIM_EXIT_RIGHT_IN, vx, vy);
    }

    private static double[] aim(double[] pose, double x, double y, double facing, double exitRight, double vx, double vy) {
        double dx = x - pose[0], dy = y - pose[1], r = Math.hypot(dx, dy);
        if (r < 6) return null;                              // on top of it: no way to face
        double there = Math.atan2(dy, dx) - pose[2];         // the cell's direction from the robot's front
        return new double[]{wrap(there - Math.toRadians(facing) + Math.asin(exitRight / r)),
                (vx * Math.sin(there) - vy * Math.cos(there)) / r};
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
        if (!SHOT_LIGHT_ON) { state = "off (SHOT_LIGHT_ON = false)"; return; }
        if (!loc.hasPose()) { state = "YELLOW: no position (check Pinpoint and Odometry Setup)"; return; }
        boolean fixed = loc.isOnField();
        if (byDistance) updateAnySpeed(startRpm, shortRpm, fixed ? loc.getX() : loc.getOdomX(),
                fixed ? loc.getY() : loc.getOdomY(), fixed ? loc.getHeading() : loc.getOdomHeading(), fixed, FieldView.getStart());
        else updatePreset(startRpm, fixed ? loc.getX() : loc.getOdomX(), fixed ? loc.getY() : loc.getOdomY(),
                fixed ? loc.getHeading() : loc.getOdomHeading(), fixed, FieldView.getStart());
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
            state = "YELLOW: " + name + (Double.isNaN(rpm) ? " | select A or Y"
                    : String.format(Locale.US, " | no good spot at %.0f rpm (there are at %.0f-%.0f)",
                            rpm, speeds[0], speeds[speeds.length - 1]));
            return;
        }
        int table = 2 * closest + (farSide ? 1 : 0);
        show(name + String.format(Locale.US, " %.0f rpm", speeds[closest]), presetZone(
                fieldPose(x, y, heading, fieldFix, start), SimShotDatabase.ARCS[table], SimShotDatabase.SPOTS[table]));
    }

    /** The speed follows the distance: green wherever some speed scores, and the battery gives it. */
    void updateAnySpeed(double rpm, double shortRpm, double x, double y, double heading, boolean fieldFix, FieldStart start) {
        int cell = farSide ? 1 : 0;
        show(presetName(fieldFix, start) + String.format(Locale.US, " %.0f rpm for here", rpm), presetZone(
                fieldPose(x, y, heading, fieldFix, start), SimShotDatabase.ANY_ARCS[cell], SimShotDatabase.ANY_SPOTS[cell]));
        if (green && shortRpm > SHOT_LIGHT_SHORT_RPM) {
            green = false;
            state = String.format(Locale.US, "RED: this battery is %.0f rpm short of the %.0f rpm needed here | easier at %.0f in (now %.0f)",
                    shortRpm, rpm, zone.radius, zone.distance);
        }
    }

    private String presetName(boolean fieldFix, FieldStart start) {
        return (blueAlliance ? "blue " : "red ") + (farSide ? "far-side" : "start-side") + " | "
                + (fieldFix ? "Limelight" : start != null ? "web INIT" : "sim INIT");
    }

    private ShotZone presetZone(double[] pose, double[][] arcs, double[][] spots) {
        double side = blueAlliance ? -1 : 1, cellX = side * (farSide ? -1 : 1) * SimShotDatabase.CELL_OFFSET_IN;
        return new ShotZone(pose[0], pose[1], pose[2], Math.toRadians(SHOOTER_FACING_DEG),
                cellX, side * SimShotDatabase.RED_INIT_Y, cellX > 0 ? 0 : Math.PI, true, arcs, spots);
    }

    private void show(String name, ShotZone current) {
        zone = current;
        double turn = Math.toDegrees(zone.turn);
        green = zone.inZone;
        state = String.format(Locale.US,
                "%s: %s | %s | range %.1f in (%.1f-%.1f), approach %+.0f deg, %s %+.0f deg",
                green ? "GREEN" : "RED", name, green ? "IN ZONE" : "OUTSIDE",
                zone.distance, zone.low, zone.high, Math.toDegrees(zone.approach),
                Math.abs(turn) <= SHOT_LIGHT_ANGLE_DEG ? "aligned" : "turn", turn);
    }

    public void publishView(boolean shooterOn) {
        FieldView.setShot(getSign().color, state, shooterOn, zone);
    }

    /** One line for the Driver Station. */
    public String describe() {
        // The web page gets the same point and heading as numbers in the zone.
        return zone == null ? state : state + String.format(Locale.US, " | best spot near you (%.1f, %.1f), about %.1f of 4 go in",
                zone.pointX, zone.pointY, zone.expected);
    }

    private static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
