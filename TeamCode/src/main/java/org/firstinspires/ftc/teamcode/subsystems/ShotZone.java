package org.firstinspires.ftc.teamcode.subsystems;

/** One snapshot shared by the position light, Driver Station and field page.
 * Coordinates are inches, headings are CCW radians from +X. The simulation
 * stores each radius followed by pairs of angular limits in degrees from axis.
 */
public final class ShotZone {
    public final double x, y, radius, tolerance, axis, halfAngle;
    public final boolean field, inZone;
    public final double distance, approach, turn;
    public final double pointX, pointY, pointHeading;
    public final double[][] arcs;

    ShotZone(double robotX, double robotY, double heading, double facing,
             double x, double y, double radius, double tolerance, double axis,
             double markHalfAngle, boolean field, double[][] arcs) {
        this.x = x;
        this.y = y;
        this.radius = radius;
        this.tolerance = tolerance;
        this.axis = axis;
        this.field = field;
        this.arcs = arcs;
        halfAngle = arcs == null ? markHalfAngle : Math.PI;

        double dx = robotX - x, dy = robotY - y;
        distance = Math.hypot(dx, dy);
        approach = distance == 0 ? 0 : wrap(Math.atan2(dy, dx) - axis);
        turn = wrap(Math.atan2(-dy, -dx) - heading - facing);
        boolean atRange = Math.abs(distance - radius) <= tolerance + 1e-9;
        if (arcs == null) {
            // A manually marked spot stays at the midpoint of its own arc.
            inZone = atRange && Math.abs(approach) <= halfAngle + 1e-9;
            pointX = x + radius * Math.cos(axis);
            pointY = y + radius * Math.sin(axis);
        } else {
            // The projection on a circular arc is either on the same ray or at
            // one of its ends. Compare both ends across the +/-180 degree seam.
            boolean inside = false;
            double bestDistance = Double.POSITIVE_INFINITY;
            double bestX = x, bestY = y;
            double degrees = Math.toDegrees(approach);
            for (double[] row : arcs) {
                double r = row[0];
                if (Math.abs(r - radius) > tolerance + 0.5) continue;
                for (int i = 1; i < row.length; i += 2) {
                    double low = row[i], high = row[i + 1];
                    double angle;
                    if (degrees >= low - 1e-9 && degrees <= high + 1e-9) {
                        if (atRange && Math.abs(distance - r) <= 0.5 + 1e-9) inside = true;
                        angle = approach;
                    } else {
                        double toLow = wrap(Math.toRadians(low) - approach);
                        double toHigh = wrap(Math.toRadians(high) - approach);
                        angle = approach + (Math.abs(toLow) < Math.abs(toHigh) ? toLow : toHigh);
                    }
                    double px = x + r * Math.cos(axis + angle);
                    double py = y + r * Math.sin(axis + angle);
                    double d = Math.hypot(px - robotX, py - robotY);
                    if (d < bestDistance) {
                        bestDistance = d;
                        bestX = px;
                        bestY = py;
                    }
                }
            }
            inZone = inside;
            pointX = bestX;
            pointY = bestY;
        }
        pointHeading = wrap(Math.atan2(y - pointY, x - pointX) - facing);
    }

    private static double wrap(double radians) {
        return Math.IEEEremainder(radians, 2 * Math.PI);
    }
}
