package org.firstinspires.ftc.teamcode.subsystems;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * The pods weighed against the drive motors (22 Dec 2026, team idea: work out from the motor powers, their
 * time and the heading where the robot should have gone, and weigh that with the real odometry).
 *
 * The motors' estimate: each axis (forward, left) runs after power x battery x the wheels' free speed with a
 * lag (ODO_MOTOR_LAG_S). It is roughly right while the robot drives freely, and completely wrong while it
 * pushes on a wall or is pushed. So the weight is not a fixed number:
 *
 *  - Pod speed possible: the pod counts 100 %, the motors 0 %.
 *  - A pod that stops or slows faster than the tiles' grip could slow the robot (ODO_MAX_G) AND comes back up
 *    faster than the motors could speed it up again was not touching the floor (a bump, a tile edge): the
 *    robot drove on all the time. The part it missed is put back, ODO_MOTOR_WEIGHT of it with the motors'
 *    speeds, the rest with the pod's own speeds before and after. A robot that hit a wall or another robot
 *    can't come back up that fast, so nothing is put in then. Only while the driver drives.
 *
 * Simulated (tools/physim/odoblend.py: 20 random drives of 25 s, a pod losing 0.04-0.25 s of its motion every 0.8-3 s): 23.7 -> 8.7 in
 * off in the open, 10.6 -> 6.9 in with walls and hits, and good pods stay exactly as good. A fixed blend with
 * 10 % motors made good pods 26 in wrong (walls and hits), 5 in in the open: that is why there is none.
 * What it can't see: a pod that always reads a few % short, or doesn't come back within ODO_GAP_MAX_S.
 *
 * It also checks WHICH WAY each pod counts: driving, the motors and the pod must go the same way. This is
 * what lets TeleOp use an old or a rough Odometry Setup:
 *  - setup not checked: the first ODO_CHECK_S of clear driving on an axis decides. Opposite: that pod is turned
 *    round for this run (its offset with it), and what it counted so far too. Nothing is saved.
 *  - setup checked: opposite means the MOTORS are wired wrong (LF / LB or RF / RB): the counter hit would run
 *    away, so it stays off until they agree.
 * 400 simulated decisions with the pods right and 400 backwards, robots hitting ours: none wrong.
 *
 * No hardware in here: the PC tests run it. Inches, seconds, radians, + = forward, left, counter-clockwise.
 */
public class OdometryBlend {

    /** One pod: its motion since the last read against what the robot can do. */
    private static class Axis {
        double model = 0, speed = 0, before = 0;         // in/s: the motors' estimate, the pod now, the read before
        double missedX = 0, missedY = 0, filled = 0;     // put back by the last read (odometry frame), this run (in)
        double pathX = 0, pathY = 0;                     // the pod's own way so far (odometry frame)
        int way = 1, gaps = 0;
        boolean agreed = false, against = false;
        double score = 0;

        private boolean gap = false;
        private double gapSpeed, gapS;
        /** The gap so far: {seconds, pod speed, motors' speed, x and y of this axis in the odometry frame}. */
        private final List<double[]> reads = new ArrayList<>();

        void newRead() { missedX = missedY = 0; }

        void lost() { gap = false; reads.clear(); }

        void step(double dt, double moved, boolean driven, double ax, double ay) {
            double p = moved / dt, last = speed;
            double limit = ODO_MAX_G * 386 * dt + ODO_JUMP_IPS;
            if (!driven) {
                lost();
            } else if (!gap) {
                double dir = Math.signum(last);
                if (Math.abs(last) > 8 && (last - p) * dir > limit && p * dir > -6) {
                    gap = true;                          // stopped faster than the robot can
                    gapSpeed = last;
                    gapS = dt;
                    reads.clear();
                    reads.add(new double[]{dt, p, model, ax, ay});
                }
            } else {
                double dir = Math.signum(gapSpeed);
                gapS += dt;
                boolean back = (p - last) * dir > limit
                        || (p - before) * dir > limit + ODO_MAX_G * 386 * dt && p * dir > last * dir;   // over two reads
                if (back && p * dir > 0.5 * Math.abs(gapSpeed)) {
                    fill(p, dir);
                    lost();
                } else if (gapS > ODO_GAP_MAX_S || p * dir < -6) {
                    lost();                              // it really stopped (a wall, a robot, the brakes)
                } else {
                    reads.add(new double[]{dt, p, model, ax, ay});
                }
            }
            before = last;
            speed = p;
        }

        private void fill(double p, double dir) {
            double t = 0, model0 = reads.get(0)[2], in = 0;
            for (double[] r : reads) {
                t += r[0];
                double k = t / gapS, line = gapSpeed + (p - gapSpeed) * k;
                double motors = r[2] + (gapSpeed - model0) * (1 - k) + (p - model) * k;    // their shape, through both ends
                double v = ODO_MOTOR_WEIGHT * motors + (1 - ODO_MOTOR_WEIGHT) * line, d = (v - r[1]) * r[0];
                if (d * dir <= 0) continue;
                missedX += d * r[3];
                missedY += d * r[4];
                in += Math.abs(d);
            }
            filled += in;
            gaps++;
        }

        /** Do the motors and the pod go the same way? */
        void check(double dt, double goal, boolean checkedSetup) {
            if (agreed || goal * model <= 0 || Math.abs(model) < 15 || Math.abs(speed) < 8) return;
            score = Math.max(-ODO_CHECK_S, score + (model * speed > 0 ? dt : -dt));
            if (score >= ODO_CHECK_S) {
                agreed = true;
                against = false;
            } else if (score <= -ODO_CHECK_S) {
                if (checkedSetup) {
                    against = true;                      // may still come right: keep looking
                } else {
                    agreed = true;
                    way = -1;
                    lost();
                }
            }
        }
    }

    private final boolean checkedSetup;
    private final Axis forward = new Axis(), left = new Axis();
    private boolean started = false;
    private double lastX, lastY, lastH;                  // the Pinpoint's pose at the last read
    private double x, y, dx, dy, fillX, fillY;

    /** @param checkedSetup the Odometry Setup made sure which way the pods count */
    public OdometryBlend(boolean checkedSetup) { this.checkedSetup = checkedSetup; }

    /**
     * Every Pinpoint read.
     * @param dt            seconds since the last one    @param px, py, h  the Pinpoint's pose
     * @param powerForward  the drive's power since then, forward and to the left (-1 to 1)
     * @param driven        the driver's stick moves the robot (not a hold)
     */
    public void update(double dt, double px, double py, double h, double powerForward, double powerLeft,
                       double volts, boolean driven) {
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
        f *= forward.way;
        l *= left.way;
        dx = f * c - l * s;
        dy = f * s + l * c;

        forward.newRead();
        left.newRead();
        if (dt > 1e-3 && dt < 0.2) {
            double free = DRIVE_FREE_RPM * 2 * Math.PI / 60 * DRIVE_WHEEL_RADIUS_MM / 25.4 * volts / NOMINAL_VOLTAGE;
            double lag = 1 - Math.exp(-dt / ODO_MOTOR_LAG_S), goalF = powerForward * free, goalL = powerLeft * free;
            forward.model += (goalF - forward.model) * lag;
            left.model += (goalL - left.model) * lag;
            forward.step(dt, f, driven && ODO_FILL_GAPS, c, s);
            left.step(dt, l, driven && ODO_FILL_GAPS, -s, c);
            fillX += forward.missedX + left.missedX;
            fillY += forward.missedY + left.missedY;
            if (driven) {
                forward.check(dt, goalF, checkedSetup);
                left.check(dt, goalL, checkedSetup);
            }
        } else {                                                                           // reads were missing
            forward.lost();
            left.lost();
        }
        x = px + fillX - (forward.way < 0 ? 2 * forward.pathX : 0) - (left.way < 0 ? 2 * left.pathX : 0);
        y = py + fillY - (forward.way < 0 ? 2 * forward.pathY : 0) - (left.way < 0 ? 2 * left.pathY : 0);
    }

    /** The position (odometry frame), with what the pods missed. */
    public double getX() { return x; }
    public double getY() { return y; }
    /** The pods' motion in the last read alone, for the speeds: a gap put back or a pod turned round is not one. */
    public double getDx() { return dx; }
    public double getDy() { return dy; }

    /** The counter hit may use the position: driving towards a point makes the pods count towards it. */
    public boolean isDirectionOk() {
        return checkedSetup ? !forward.against && !left.against : forward.agreed && left.agreed;
    }

    /** Put back so far this run (in), and how many gaps. */
    public double getFilled() { return forward.filled + left.filled; }
    public int getGaps() { return forward.gaps + left.gaps; }

    /** For the Driver Station, "" = nothing to say. */
    public String describe() {
        String s = "";
        if (checkedSetup && !isDirectionOk()) {
            s = "!! The robot goes " + (left.against ? "LEFT / RIGHT" : "FORWARD / BACK") + " the other way than its motors are told:"
                    + " check the drive motors' plugs and names (33541: Hardware Check). Counter hit OFF";
        } else if (!isDirectionOk()) {
            s = "checking the pods against the motors: drive " + (forward.agreed ? "" : "forward / back")
                    + (forward.agreed || left.agreed ? "" : " and ") + (left.agreed ? "" : "sideways") + " a moment (counter hit waits)";
        } else if (forward.way < 0 || left.way < 0) {
            s = (forward.way < 0 && left.way < 0 ? "both pods count" : forward.way < 0 ? "the forward pod counts" : "the sideways pod counts")
                    + " backwards in the saved setup: turned round for this run";
        }
        if (getGaps() > 0) s += String.format(Locale.US, "%s%.1f in put back that a pod missed (%d bumps)", s.isEmpty() ? "" : " | ", getFilled(), getGaps());
        return s;
    }
}
