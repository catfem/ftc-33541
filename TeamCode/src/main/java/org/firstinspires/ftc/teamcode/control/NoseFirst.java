package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.subsystems.Localizer;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Nose first: on a long drive at full stick the robot turns its nearest end, front or back, the way it drives, because a mecanum
 * robot is fastest that way (NOSE_FIRST in RobotConstants). Only with field-centric driving: the way it drives stays the stick's.
 *
 * The driver has the last word: the right stick stops it until the left stick is let go of full, and letting go of the left
 * stick stops the turn where it is. DriveAssist does the turning. Mirrored in drivesim2d.py (Robot.nose).
 */
public class NoseFirst {

    private double fullSince = Double.NaN;     // s, NaN: the stick isn't full
    private double end = Double.NaN;           // the end that turns that way: 0 = front, PI = back, NaN: not turning
    private boolean byHand = false;            // the driver turned: not again before the left stick was let go of full

    /**
     * Once per loop.
     * @param forward  left stick, + = away from the driver     @param strafe  + = right
     * @param turning  the right stick turns
     * @param heading  the robot's heading from the driver's forward (rad, + = left)
     * @param may      nothing else needs the robot's heading now
     * @return what is left to turn (rad, + = left), NaN = nothing to do
     */
    public double update(double now, double forward, double strafe, boolean turning, double heading, boolean may) {
        boolean full = Math.hypot(forward, strafe) >= NOSE_STICK;
        if (!full) byHand = false;
        else if (turning) byHand = true;
        if (!full || !may || byHand) {
            fullSince = Double.NaN;
            end = Double.NaN;
            return Double.NaN;
        }
        if (Double.isNaN(fullSince)) fullSince = now;
        double off = Localizer.wrap(Math.atan2(-strafe, forward) - heading);
        if (Double.isNaN(end)) {
            double nearest = Math.abs(off) <= Math.PI / 2 ? 0 : Math.PI, left = Math.toDegrees(Math.abs(Localizer.wrap(off - nearest)));
            if (now - fullSince < NOSE_AFTER_S || left < NOSE_FROM_DEG || left > NOSE_TO_DEG) return Double.NaN;
            end = nearest;
        }
        double left = Localizer.wrap(off - end), deg = Math.toDegrees(Math.abs(left));
        if (deg <= NOSE_DONE_DEG || deg > NOSE_TO_DEG + 15) {      // there, or the driver steers somewhere else
            end = Double.NaN;
            return Double.NaN;
        }
        return left;
    }
}
