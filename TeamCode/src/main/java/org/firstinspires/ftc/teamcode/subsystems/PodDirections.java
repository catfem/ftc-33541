package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Which way does each odometry pod count? The position itself is the pods' alone: nothing in here adds, removes
 * or estimates distance (a motor estimate that filled in for a pod was tried and taken out again, 22 Dec 2026).
 *
 * While the driver drives, the robot must go the way the motors push it. This is what lets TeleOp use an old or
 * a rough Odometry Setup:
 *  - setup not checked: the first ODO_CHECK_S of clear driving on an axis decides. Opposite: that pod is turned
 *    round for this run (its offset with it), and what it counted so far too. Nothing is saved.
 *  - setup checked: opposite means the MOTORS are wired wrong (LF / LB or RF / RB): the counter hit would run
 *    away, so it stays off until they agree.
 *
 * No hardware in here: the PC tests run it. Inches, seconds, radians, + = forward, left, counter-clockwise.
 */
public class PodDirections {

    /** One pod. */
    private static class Axis {
        double push = 0;                     // the motors' power, followed slowly: the robot needs time to turn back
        double pathX = 0, pathY = 0;         // the pod's own way so far (odometry frame)
        int way = 1;
        boolean agreed = false, against = false;
        double score = 0;

        void check(double dt, double power, double speed, boolean checkedSetup) {
            push += (power - push) * (1 - Math.exp(-dt / 0.2));
            if (agreed || power * push <= 0 || Math.abs(push) < 0.16 || Math.abs(speed) < 8) return;
            score = Math.max(-ODO_CHECK_S, score + (push * speed > 0 ? dt : -dt));
            if (score >= ODO_CHECK_S) {
                agreed = true;
                against = false;
            } else if (score <= -ODO_CHECK_S) {
                if (checkedSetup) {
                    against = true;          // may still come right: keep looking
                } else {
                    agreed = true;
                    way = -1;
                }
            }
        }
    }

    private final boolean checkedSetup;
    private final Axis forward = new Axis(), left = new Axis();
    private boolean started = false;
    private double lastX, lastY, lastH;      // the Pinpoint's pose at the last read
    private double x, y, dx, dy;

    /** @param checkedSetup the Odometry Setup made sure which way the pods count */
    public PodDirections(boolean checkedSetup) { this.checkedSetup = checkedSetup; }

    /**
     * Every Pinpoint read.
     * @param dt            seconds since the last one    @param px, py, h  the Pinpoint's pose
     * @param powerForward  the drive's power since then, forward and to the left (-1 to 1)
     * @param driven        the driver's stick moves the robot (not a hold)
     */
    public void update(double dt, double px, double py, double h, double powerForward, double powerLeft, boolean driven) {
        if (!started) {
            started = true;
            lastX = px; lastY = py; lastH = h;
            x = px; y = py;
            return;
        }
        double mid = (h + lastH) / 2, c = Math.cos(mid), s = Math.sin(mid);
        double mx = px - lastX, my = py - lastY;
        lastX = px; lastY = py; lastH = h;
        double f = mx * c + my * s, l = -mx * s + my * c;                                  // as the pods count
        forward.pathX += f * c;  forward.pathY += f * s;
        left.pathX -= l * s;     left.pathY += l * c;
        if (driven && dt > 1e-3 && dt < 0.2) {
            forward.check(dt, powerForward, f / dt, checkedSetup);
            left.check(dt, powerLeft, l / dt, checkedSetup);
        }
        x = px;                                                                            // exactly the pods' position,
        y = py;
        dx = mx;
        dy = my;
        if (forward.way < 0) {                                                             // unless one counts backwards
            x -= 2 * forward.pathX;  y -= 2 * forward.pathY;
            dx -= 2 * f * c;         dy -= 2 * f * s;
        }
        if (left.way < 0) {
            x -= 2 * left.pathX;     y -= 2 * left.pathY;
            dx += 2 * l * s;         dy -= 2 * l * c;
        }
    }

    /** The pods' position (odometry frame). */
    public double getX() { return x; }
    public double getY() { return y; }
    /** The pods' motion in the last read, for the speeds: turning a pod round is not a motion. */
    public double getDx() { return dx; }
    public double getDy() { return dy; }

    /** The counter hit may use the position: driving towards a point makes the pods count towards it. */
    public boolean isDirectionOk() {
        return checkedSetup ? !forward.against && !left.against : forward.agreed && left.agreed;
    }

    /** For the Driver Station, "" = nothing to say. */
    public String describe() {
        if (checkedSetup && !isDirectionOk())
            return "!! The robot goes " + (left.against ? "LEFT / RIGHT" : "FORWARD / BACK") + " the other way than its motors are told:"
                    + " check the drive motors' plugs and names (33541: Hardware Check). Counter hit OFF";
        if (!isDirectionOk())
            return "checking which way they count: drive " + (forward.agreed ? "" : "forward / back")
                    + (forward.agreed || left.agreed ? "" : " and ") + (left.agreed ? "" : "sideways") + " a moment (counter hit waits)";
        if (forward.way < 0 || left.way < 0)
            return (forward.way < 0 && left.way < 0 ? "both pods count" : forward.way < 0 ? "the forward pod counts" : "the sideways pod counts")
                    + " backwards in the saved setup: turned round for this run";
        return "";
    }
}
