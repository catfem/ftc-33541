package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.web.FieldStart;
import org.firstinspires.ftc.teamcode.web.FieldView;

import java.util.Locale;
import java.util.function.Supplier;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Can a burst score from where the robot stands? StatusLight shows it (and other things) on the RGB light:
 *
 *   GREEN  - robot centre inside the shooting area, and the camera confirms the place (SHOT_LIGHT_NEEDS_CAMERA). Aim is reported separately.
 *   RED    - robot centre outside the shooting area
 *   RED / ORANGE in turn - no burst scores from here, and the battery is too weak even at the wall: charge it (team, 24 Dec 2026)
 *   YELLOW - only the math says so, the camera doesn't confirm it. Blinking: the robot doesn't know: no position (Odometry Setup not
 *            saved), or no good spot at this speed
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

    /**
     * What it says, put together only when somebody reads it (ten times a second). String.format is slow, and the loop runs up to 200
     * times a second: these words took a quarter of its computing time (24 Dec 2026).
     */
    private Supplier<String> state = () -> "";
    private double vx = 0, vy = 0;                           // the robot's speed (forward, left, in/s) for the light
    private boolean green = false, batteryLow = false;
    /** Why the camera doesn't confirm the place (Localizer.getCameraDoubt), null = it does, or nobody asks it. */
    private Supplier<String> cameraDoubt = null;
    /** The cell that is NOT up at the start of a match. */
    private boolean farSide;
    private boolean blueAlliance;
    private ShotZone zone;
    /** The half of the field (+1 / -1 = x) the cell was picked for, 0 = not yet. */
    private int half = 0;
    /** This far (in) over the middle the robot is in the other half. */
    private static final double OVER_MIDDLE_IN = 6;

    public void toggleAlliance() { blueAlliance = !blueAlliance; half = 0; }
    public void setBlueAlliance(boolean blue) { if (blue != blueAlliance) toggleAlliance(); }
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

    /** The math and the camera agree: a burst scores from here. */
    public boolean isGreen() { return green && cameraDoubt == null; }
    public StatusLight.Sign getSign() {
        return !SHOT_LIGHT_ON ? StatusLight.Sign.OFF : !green && batteryLow ? StatusLight.Sign.LOW_BATTERY : zone == null ? StatusLight.Sign.UNKNOWN : !green ? StatusLight.Sign.NO_SHOT
                : cameraDoubt == null ? StatusLight.Sign.SHOOT : StatusLight.Sign.MATH_ONLY;
    }

    /**
     * Where the robot stands from the selected cell: {inches from its opening, degrees off the way it faces, rpm more because it
     * drives}, or null (no position). While it drives: the place whose speed it needs (DrivingShot).
     */
    public double[] spot(Localizer loc) { return loc.hasPose() ? presetSpot(pose(loc), loc.getVx(), loc.getVy()) : null; }

    /** The same from this field pose at this speed (forward, left, in/s). */
    public double[] presetSpot(double[] pose, double vx, double vy) {
        DrivingShot d = driving(pose, vx, vy);
        double[] at = spot(d.speedX, d.speedY);
        return new double[]{at[0], at[1], d.rpm, d.to, d.left};
    }

    /** A shot from here at this speed can go in (WalkingShot waits until then). */
    public boolean canGoIn(Localizer loc) { return !loc.hasPose() || canGoIn(pose(loc), loc.getVx(), loc.getVy()); }

    /** The same from this field pose at this speed. Not from further than 68 in: there the speed by distance ends (DistanceSpeed). */
    public boolean canGoIn(double[] pose, double vx, double vy) {
        double[] at = presetSpot(pose, vx, vy);
        return driving(pose, vx, vy).in >= SHOT_WALK_IN && at[0] < 68 && DistanceSpeed.canScore(at[0], at[1]);
    }

    /** {x, y, heading} on the field as the light and the aim use it, or null (no position). Without the camera: from the INIT spot. */
    public double[] getFieldPose(Localizer loc) { return loc.hasPose() ? pose(loc) : null; }

    /** The opening of the cell it aims at: x, y on the field (in). */
    public double[] getCell() { return new double[]{cellX(), cellY()}; }

    private double[] pose(Localizer loc) {
        boolean fixed = loc.isOnField();
        return fieldPose(fixed ? loc.getX() : loc.getOdomX(), fixed ? loc.getY() : loc.getOdomY(),
                fixed ? loc.getHeading() : loc.getOdomHeading(), fixed, FieldView.getStart());
    }

    private DrivingShot driving(double[] pose, double vx, double vy) {
        double c = Math.cos(pose[2]), s = Math.sin(pose[2]);
        return new DrivingShot(pose[0], pose[1], vx * c - vy * s, vx * s + vy * c, cellX(), cellY());
    }

    private double cellX() { return (blueAlliance ? -1 : 1) * (farSide ? -1 : 1) * SimShotDatabase.CELL_OFFSET_IN; }
    private double cellY() { return (blueAlliance ? -1 : 1) * SimShotDatabase.RED_INIT_Y; }

    double[] spot(double fieldX, double fieldY) {
        double cellX = cellX(), dx = fieldX - cellX, dy = fieldY - cellY();
        return new double[]{Math.hypot(dx, dy), Math.toDegrees(wrap(Math.atan2(dy, dx) - (cellX > 0 ? 0 : Math.PI)))};
    }

    /**
     * Auto aim: {how far to turn so the shot goes at the cell's middle (rad, + = left), how fast that
     * changes while the robot drives (rad/s)}, or null (no position).
     * @param shoots  the trigger is held: while it drives it aims beside the cell then, ahead of the pollen's drift (DrivingShot). Not
     *                shooting it aims straight at the cell. Before 24 Dec 2026 it always aimed beside it: with every touch of the left stick
     *                the robot swung 15-20 deg to one side and back.
     */
    public double[] aim(Localizer loc, boolean shoots) {
        return loc.hasPose() ? presetAim(pose(loc), loc.getVx(), loc.getVy(), System.nanoTime() / 1e9, shoots) : null;
    }

    /** The same from this field pose at time t (s). */
    public double[] presetAim(double[] pose, double vx, double vy, double t, boolean shoots) {
        if (shoots) return presetAim(pose, vx, vy, t);
        leadT = Double.NaN;                                  // the trigger pulled: the whole lead at once
        return aim(pose, cellX(), cellY(), SHOOTER_FACING_DEG, AIM_EXIT_RIGHT_IN, vx, vy);
    }

    /** The lead of the last loops, running after it by SHOT_LEAD_RATE_S, and when that was (s). */
    private double leadBefore = 0, leadT = Double.NaN;

    /**
     * The same, once per loop at time t (s): when the robot gets faster or turns round, the aim beside the cell swings over. How fast
     * is part of the rate, or the robot would turn after it.
     */
    public double[] presetAim(double[] pose, double vx, double vy, double t) {
        double[] aim = presetAim(pose, vx, vy);
        double lead = driving(pose, vx, vy).lead, dt = t - leadT;
        leadT = t;
        if (aim == null || !(dt < 0.2) || SHOT_LEAD_RATE_S <= 0) {      // the first one after a while
            leadBefore = lead;
            return aim;
        }
        double rate = (lead - leadBefore) / SHOT_LEAD_RATE_S;
        leadBefore += rate * Math.min(dt, SHOT_LEAD_RATE_S);
        aim[1] += Math.max(-SHOT_LEAD_RATE_MAX, Math.min(SHOT_LEAD_RATE_MAX, rate));
        return aim;
    }

    /** At the preset cell from this field pose; vx, vy = the robot's speed forward and left (in/s). */
    public double[] presetAim(double[] pose, double vx, double vy) {
        DrivingShot d = driving(pose, vx, vy);
        return aim(new double[]{d.aimX, d.aimY, pose[2]}, cellX(), cellY(), SHOOTER_FACING_DEG, AIM_EXIT_RIGHT_IN, vx, vy);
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
     * byDistance = it follows the distance; shortRpm = how much of it this battery can't give; batteryLow = too weak at the wall too.
     */
    public void update(Localizer loc, double startRpm, boolean byDistance, double shortRpm, boolean batteryLow) {
        look(loc, startRpm, byDistance, shortRpm);
        setBatteryLow(batteryLow);
    }

    /** After the place: where no burst scores anyway, a battery that is too weak is what the driver has to know. */
    void setBatteryLow(boolean low) {
        batteryLow = low;
        if (!low || green || !SHOT_LIGHT_ON) return;
        Supplier<String> place = state;
        state = () -> "RED / ORANGE: CHARGE THE BATTERY, it is too weak even at the wall | " + place.get();
    }

    private void look(Localizer loc, double startRpm, boolean byDistance, double shortRpm) {
        green = false;
        zone = null;
        if (!SHOT_LIGHT_ON) { state = () -> "off (SHOT_LIGHT_ON = false)"; return; }
        if (!loc.hasPose()) { state = () -> "YELLOW: no position (check Pinpoint and Odometry Setup)"; return; }
        boolean fixed = loc.isOnField();
        vx = loc.getVx();
        vy = loc.getVy();
        if (byDistance) updateAnySpeed(startRpm, shortRpm, fixed ? loc.getX() : loc.getOdomX(),
                fixed ? loc.getY() : loc.getOdomY(), fixed ? loc.getHeading() : loc.getOdomHeading(), fixed, FieldView.getStart());
        else updatePreset(startRpm, fixed ? loc.getX() : loc.getOdomX(), fixed ? loc.getY() : loc.getOdomY(),
                fixed ? loc.getHeading() : loc.getOdomHeading(), fixed, FieldView.getStart());
        confirm(!SHOT_LIGHT_NEEDS_CAMERA || loc.isCameraSure() ? null : loc::getCameraDoubt);
    }

    /** @param doubt why the camera doesn't confirm the robot's place, null = it does */
    void confirm(Supplier<String> doubt) {
        cameraDoubt = doubt;
        if (!green || doubt == null) return;
        Supplier<String> math = state;
        state = () -> "YELLOW: only the math says yes, the camera doesn't confirm it (" + doubt.get() + ") | " + math.get();
    }

    /** The robot's window at the wall lies this much higher (rpm) than the one of the preset tables. */
    public void setAhead(double rpm) { ahead = rpm; }
    private double ahead = 0;

    void updatePreset(double startRpm, double x, double y, double heading, boolean fieldFix, FieldStart start) {
        double rpm = startRpm - ahead;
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
            state = () -> "YELLOW: " + presetName(fieldFix, start) + (Double.isNaN(rpm) ? " | select A or Y"
                    : String.format(Locale.US, " | no good spot at %.0f rpm (there are at %.0f-%.0f)",
                            startRpm, speeds[0] + ahead, speeds[speeds.length - 1] + ahead));
            return;
        }
        int table = 2 * closest + (farSide ? 1 : 0);
        double speed = speeds[closest] + ahead;
        show(() -> presetName(fieldFix, start) + String.format(Locale.US, " %.0f rpm", speed), presetZone(
                fieldPose(x, y, heading, fieldFix, start), SimShotDatabase.ARCS[table], SimShotDatabase.SPOTS[table]));
    }

    /** The speed follows the distance: green wherever some speed scores, and the battery gives it. */
    void updateAnySpeed(double rpm, double shortRpm, double x, double y, double heading, boolean fieldFix, FieldStart start) {
        int cell = farSide ? 1 : 0;
        double[] pose = fieldPose(x, y, heading, fieldFix, start);
        DrivingShot d = driving(pose, vx, vy);
        show(() -> presetName(fieldFix, start) + String.format(Locale.US, " %.0f rpm for here", rpm), presetZone(
                new double[]{d.speedX, d.speedY, pose[2]}, SimShotDatabase.ANY_ARCS[cell], SimShotDatabase.ANY_SPOTS[cell]));
        if (green && d.in < SHOT_WALK_IN) {
            green = false;
            state = () -> "RED: driving this fast this way, few go in from here";
        }
        if (green && shortRpm > SHOT_LIGHT_SHORT_RPM) {
            green = false;
            ShotZone here = zone;
            state = () -> String.format(Locale.US, "RED: this battery is %.0f rpm short of the %.0f rpm needed here | easier at %.0f in (now %.0f)",
                    shortRpm, rpm, here.radius, here.distance);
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

    private void show(Supplier<String> name, ShotZone current) {
        zone = current;
        green = current.inZone;
        state = () -> {
            double turn = Math.toDegrees(current.turn);
            return String.format(Locale.US, "%s: %s | %s | range %.1f in (%.1f-%.1f), approach %+.0f deg, %s %+.0f deg",
                    current.inZone ? "GREEN" : "RED", name.get(), current.inZone ? "IN ZONE" : "OUTSIDE",
                    current.distance, current.low, current.high, Math.toDegrees(current.approach),
                    Math.abs(turn) <= SHOT_LIGHT_ANGLE_DEG ? "aligned" : "turn", turn);
        };
    }

    public void publishView(boolean shooterOn) {
        FieldView.setShot(getSign().color, state.get(), shooterOn, zone);
    }

    /** One line for the Driver Station. */
    public String describe() {
        // The web page gets the same point and heading as numbers in the zone.
        return zone == null ? state.get() : state.get() + String.format(Locale.US, " | best spot near you (%.1f, %.1f), about %.1f of 4 go in",
                zone.pointX, zone.pointY, zone.expected);
    }

    private static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
