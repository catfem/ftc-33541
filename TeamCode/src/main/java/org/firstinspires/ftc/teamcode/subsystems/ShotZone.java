package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.RobotConstants;

/** One snapshot shared by the position light, Driver Station and field page.
 * Coordinates are inches, headings are CCW radians from +X.
 *
 * A marked spot is one range +/- tolerance over an arc. A simulated preset is an area: arcs holds a
 * row per range (SimShotDatabase.RANGE_STEP_IN apart), each a range followed by pairs of angular
 * limits in degrees from the axis; spots holds its best places {degrees from the axis, range,
 * pollen expected in out of 4}.
 */
public final class ShotZone {
    public final double x, y, radius, tolerance, axis, halfAngle;
    public final boolean field, inZone;
    public final double distance, approach, turn;
    /** Scoring ranges on the robot's bearing (or on the suggested spot's, when it has none). */
    public final double low, high;
    /** The marked spot, or the preset's best spot nearest to the robot. */
    public final double pointX, pointY, pointHeading;
    /** Pollen expected in out of 4 at the suggested spot (NaN: marked spot). */
    public final double expected;
    public final double[][] arcs, spots;

    /**
     * Shooting from this place on the field with the speed for its distance, at the raised cell of this alliance's hive that
     * opens to this half of the field (from the other half: the cell that is up after the hive tipped).
     */
    public static ShotZone at(boolean blue, double x, double y, double heading) {
        double cellX = x < 0 ? -SimShotDatabase.CELL_OFFSET_IN : SimShotDatabase.CELL_OFFSET_IN;
        int cell = isFarCell(blue, x) ? 1 : 0;
        return new ShotZone(x, y, heading, Math.toRadians(RobotConstants.SHOOTER_FACING_DEG), cellX, (blue ? -1 : 1) * SimShotDatabase.RED_INIT_Y,
                cellX > 0 ? 0 : Math.PI, true, SimShotDatabase.ANY_ARCS[cell], SimShotDatabase.ANY_SPOTS[cell]);
    }

    /** That cell is the far-side one (not up at the start of a match). */
    public static boolean isFarCell(boolean blue, double x) { return (x < 0) != blue; }

    /** A marked spot. */
    ShotZone(double robotX, double robotY, double heading, double facing, double x, double y,
             double radius, double tolerance, double axis, double halfAngle, boolean field) {
        this(robotX, robotY, heading, facing, x, y, radius, tolerance, axis, halfAngle, field, null, null);
    }

    /** A simulated preset. */
    ShotZone(double robotX, double robotY, double heading, double facing, double x, double y,
             double axis, boolean field, double[][] arcs, double[][] spots) {
        this(robotX, robotY, heading, facing, x, y, 0, 0, axis, Math.PI, field, arcs, spots);
    }

    private ShotZone(double robotX, double robotY, double heading, double facing, double x, double y,
                     double markRadius, double tolerance, double axis, double halfAngle, boolean field,
                     double[][] arcs, double[][] spots) {
        this.x = x;
        this.y = y;
        this.tolerance = tolerance;
        this.axis = axis;
        this.halfAngle = halfAngle;
        this.field = field;
        this.arcs = arcs;
        this.spots = spots;

        double dx = robotX - x, dy = robotY - y;
        distance = Math.hypot(dx, dy);
        approach = distance == 0 ? 0 : wrap(Math.atan2(dy, dx) - axis);
        turn = wrap(Math.atan2(-dy, -dx) - heading - facing);
        if (arcs == null) {
            // A manually marked spot stays at the midpoint of its own arc.
            radius = markRadius;
            low = radius - tolerance;
            high = radius + tolerance;
            expected = Double.NaN;
            inZone = Math.abs(distance - radius) <= tolerance + 1e-9 && Math.abs(approach) <= halfAngle + 1e-9;
            pointX = x + radius * Math.cos(axis);
            pointY = y + radius * Math.sin(axis);
        } else {
            double[] nearest = null;
            double bestDistance = Double.POSITIVE_INFINITY;
            for (double[] spot : spots) {
                double a = axis + Math.toRadians(spot[0]);
                double d = Math.hypot(x + spot[1] * Math.cos(a) - robotX, y + spot[1] * Math.sin(a) - robotY);
                if (d < bestDistance) {
                    bestDistance = d;
                    nearest = spot;
                }
            }
            double a = axis + Math.toRadians(nearest[0]);
            radius = nearest[1];
            expected = nearest[2];
            pointX = x + radius * Math.cos(a);
            pointY = y + radius * Math.sin(a);
            double[] band = band(arcs, Math.toDegrees(approach), distance);
            inZone = band != null && distance >= band[0] - 1e-9 && distance <= band[1] + 1e-9;
            if (band == null) band = band(arcs, nearest[0], radius);
            low = band[0];
            high = band[1];
        }
        pointHeading = wrap(Math.atan2(y - pointY, x - pointX) - facing);
    }

    /** The unbroken run of green ranges on this bearing nearest to the distance, or null. */
    private static double[] band(double[][] arcs, double degrees, double distance) {
        final double half = SimShotDatabase.RANGE_STEP_IN / 2;
        double[] best = null;
        double bestGap = Double.POSITIVE_INFINITY, from = 0, to = Double.NEGATIVE_INFINITY;
        for (double[] row : arcs) {
            boolean inside = false;
            for (int i = 1; i < row.length; i += 2) {
                inside |= degrees >= row[i] - 1e-9 && degrees <= row[i + 1] + 1e-9;
            }
            if (!inside) continue;
            if (row[0] - half > to + 1e-9) from = row[0] - half;   // a gap: a new run starts
            to = row[0] + half;
            double gap = Math.max(0, Math.max(from - distance, distance - to));
            if (best != null && best[0] == from) best[1] = to;
            if (gap < bestGap) {
                bestGap = gap;
                best = new double[]{from, to};
            }
        }
        return best;
    }

    private static double wrap(double radians) {
        return Math.IEEEremainder(radians, 2 * Math.PI);
    }
}
