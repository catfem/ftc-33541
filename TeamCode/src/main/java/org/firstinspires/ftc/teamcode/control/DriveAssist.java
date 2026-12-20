package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Swerve-style driving on the mecanum: field-centric left stick, heading hold, position hold.
 *
 *  - Field-centric (FIELD_CENTRIC, Pinpoint gyro, no setup needed): the left stick moves the robot on the field,
 *    "forward" = away from the driver (the way the robot faced at the start, or at gamepad 1
 *    back). The stick's size is kept, so a full stick is full speed in any direction the
 *    mecanum can go (45 deg off the robot's axes the mecanum itself is 1/sqrt(2) as fast).
 *  - Heading hold (HEADING_HOLD, Pinpoint gyro): right stick turns; released, the robot first
 *    brakes the turn (HEADING_BRAKE_KD) and locks the heading only once it has stopped turning
 *    (HEADING_LOCK_RATE), so it never swings back to where the stick was let go; then it keeps
 *    that heading (bumps, uneven wheels, shots and hits can't turn it).
 *  - Position hold, the "counter hit" (POSITION_HOLD, pods + gyro, needs the setup): sticks released and the robot
 *    stopped -> its spot is locked; pushed off it, it drives back. While a burst is shooting
 *    it may use only HOLD_MAX_POWER_SHOOTING, so the flywheel's battery is not pulled down.
 *    A push harder than the tiles' grip (~100 N on a 14 kg robot) slides it anyway; it comes
 *    back when the push stops.
 *  - Track hold, the counter hit while DRIVING (TRACK_HOLD, with POSITION_HOLD; pods + gyro,
 *    needs the setup): while the left stick points one way, the robot keeps to its line. Hit
 *    from the side, it is pushed off the line and drives back onto it (perpendicular to the
 *    way it goes: the driver's speed along the line is not touched). The line follows the
 *    stick: small stick moves turn the line where the robot is; a new direction (more than
 *    TRACK_REDIRECT_DEG) starts a new line. Pushed further than TRACK_GIVE_UP_IN (held by a
 *    wall or a robot), it comes back only that far.
 *  Gains: tools/physim/drivesim2d.py (2-D mecanum + Pinpoint + these holds, 5 robots from
 *  11-18 kg, grip 0.8-1.2, loop 6-16 ms; side hits standing / driving / shooting).
 * Any stick input takes over at once: the driver's commands are never scaled down.
 *
 * Backwards-heading guard (only WITHOUT the setup: the setup checks the gyro's direction, so a
 * set-up robot never needs it): nobody has checked that the Pinpoint is the right way up. Upside
 * down, its heading runs backwards and the heading hold would turn the robot further and further
 * the wrong way. So: if the hold pushes hard one way (RUNAWAY_CMD) while the gyro says the robot
 * turns fast the OTHER way (RUNAWAY_OMEGA) for RUNAWAY_S without slowing down (below 80 % of the
 * fastest turn in that push - the hold braking a hit or a fast turn slows it within a few
 * hundredths of a second), the heading may be backwards. First time: heading hold and
 * field-centric pause RUNAWAY_PAUSE_S (a long shove from another robot looks the same). Second
 * time: off for the rest of the run, and telemetry says so. Simulated (drivesim2d.py): set up,
 * no false trips; no setup, hard hits never trip it, a 0.5 s shove pauses it; an upside-down
 * Pinpoint is caught after the robot has turned ~100 deg the wrong way.
 */
public class DriveAssist {

    private static final double RUNAWAY_CMD = 0.4, RUNAWAY_OMEGA = 1.5, RUNAWAY_S = 0.2, RUNAWAY_PAUSE_S = 2.0;

    private boolean headingLocked = false, posLocked = false, tracking = false;
    private double headingTarget = 0, holdX = 0, holdY = 0;
    private double lineDx = 1, lineDy = 0, trackX = 0, trackY = 0, trackOff = 0;   // odometry frame
    private final ElapsedTime turnIdle = new ElapsedTime();
    private final ElapsedTime loopClock = new ElapsedTime();
    private boolean headingBackwards = false;   // the guard tripped: no heading use for this run
    private double runawayS = 0, runawayPeak = 0, pauseLeftS = 0;
    private int runawayStrikes = 0;
    private String state = "driver";

    public void reset() {
        headingLocked = false;
        posLocked = false;
        tracking = false;
    }

    /**
     * @param forward  driver's left stick, + = forward (away from the driver when field-centric)
     * @param strafe   + = right
     * @param turn     right stick, + = clockwise
     * @param shooting a burst is running (position hold gentle)
     */
    public void drive(double forward, double strafe, double turn, boolean shooting,
                      Localizer loc, Drivetrain drive) {
        double dt = Math.min(loopClock.seconds(), 0.1);
        loopClock.reset();
        pauseLeftS = Math.max(0, pauseLeftS - dt);
        boolean headingOk = loc.hasHeading() && !headingBackwards && pauseLeftS <= 0;
        boolean moving = forward != 0 || strafe != 0;
        boolean turning = turn != 0;

        // ---------------- heading hold
        double turnOut = turn;
        if (turning || !HEADING_HOLD || !headingOk) {
            headingLocked = false;
            turnIdle.reset();
        } else {
            boolean braking = false;
            if (!headingLocked) {
                if (Math.abs(loc.getOmega()) < HEADING_LOCK_RATE || turnIdle.seconds() >= HEADING_LOCK_MAX_S) {
                    headingLocked = true;                 // stopped turning: keep THIS heading
                    headingTarget = loc.getOdomHeading();
                } else {
                    braking = true;                       // still turning: brake it first
                    turnOut = Math.max(-1, Math.min(1, HEADING_BRAKE_KD * loc.getOmega()));   // + = clockwise
                }
            }
            if (headingLocked) {
                double err = Localizer.wrap(headingTarget - loc.getOdomHeading());   // + = must turn left
                double ccw = Math.abs(err) < HEADING_DEADBAND_RAD ? -HEADING_KD * loc.getOmega()
                        : HEADING_KP * err - HEADING_KD * loc.getOmega() + HEADING_KS * Math.signum(err);
                turnOut = Math.max(-1, Math.min(1, -ccw));                            // + = clockwise
            }
            if ((braking || headingLocked) && !loc.isSetUp()) {
                // guard: pushing hard one way, gyro says turning fast the other way, not slowing
                double cmdCcw = -turnOut, w = Math.abs(loc.getOmega());
                if (Math.abs(cmdCcw) >= RUNAWAY_CMD && loc.getOmega() * Math.signum(cmdCcw) <= -RUNAWAY_OMEGA) {
                    if (runawayS == 0) runawayPeak = w;
                    runawayPeak = Math.max(runawayPeak, w);
                    runawayS += dt;
                    if (w < 0.8 * runawayPeak) {
                        runawayS = 0;                  // slowing down: the hold is working
                    } else if (runawayS >= RUNAWAY_S) {
                        runawayStrikes++;
                        runawayS = 0;
                        headingLocked = false;
                        turnOut = 0;
                        if (runawayStrikes >= 2) headingBackwards = true;
                        else pauseLeftS = RUNAWAY_PAUSE_S;
                        RobotLog.ww("33541", "Heading hold pushed %+.2f but the gyro turned %+.1f rad/s the other way"
                                + " for %.2f s (no setup): heading backwards (Pinpoint upside down?) or a long shove. %s",
                                cmdCcw, loc.getOmega(), RUNAWAY_S, headingBackwards
                                        ? "Second time: heading hold and field-centric OFF for this run."
                                        : "Heading hold and field-centric paused " + RUNAWAY_PAUSE_S + " s.");
                    }
                } else {
                    runawayS = 0;
                }
            }
        }

        // ---------------- field-centric
        double f = forward, s = strafe;
        if (FIELD_CENTRIC && headingOk && moving) {
            double th = loc.getDriverHeading();      // robot's heading from the driver's forward, CCW +
            double c = Math.cos(th), sn = Math.sin(th);
            f = forward * c - strafe * sn;
            s = forward * sn + strafe * c;
        }

        // ---------------- track hold (counter hit while driving)
        // robot-centric + turning: the stick's direction turns with the robot - no fixed line
        if (moving && POSITION_HOLD && TRACK_HOLD && loc.hasPose() && !headingBackwards
                && (FIELD_CENTRIC && headingOk || !turning)) {
            double h = loc.getOdomHeading(), c = Math.cos(h), sn = Math.sin(h);
            double dx = f * c + s * sn, dy = f * sn - s * c;          // stick direction, odometry frame
            double n = Math.hypot(dx, dy);
            dx /= n;
            dy /= n;
            if (!tracking || dx * lineDx + dy * lineDy < Math.cos(Math.toRadians(TRACK_REDIRECT_DEG))) {
                tracking = true;                                       // new line through here
                trackX = loc.getOdomX();
                trackY = loc.getOdomY();
            }
            lineDx = dx;
            lineDy = dy;
            double nx = -dy, ny = dx;                                  // left of the way it goes
            double off = (trackX - loc.getOdomX()) * nx + (trackY - loc.getOdomY()) * ny;   // + = line is to its left
            off = Math.max(-TRACK_GIVE_UP_IN, Math.min(TRACK_GIVE_UP_IN, off));
            trackX = loc.getOdomX() + off * nx;                        // the line turns where the robot is
            trackY = loc.getOdomY() + off * ny;
            double vX = loc.getVx() * c - loc.getVy() * sn, vY = loc.getVx() * sn + loc.getVy() * c;
            double vOff = vX * nx + vY * ny;                           // speed to the left of the line
            double push = Math.abs(off) < TRACK_DEADBAND_IN ? -TRACK_KD_PER_IPS * vOff
                    : TRACK_KP_PER_IN * off - TRACK_KD_PER_IPS * vOff + TRACK_KS * Math.signum(off);
            double max = shooting ? Math.min(TRACK_MAX_POWER, HOLD_MAX_POWER_SHOOTING) : TRACK_MAX_POWER;
            push = Math.max(-max, Math.min(max, push));
            f += push * (nx * c + ny * sn);                            // to robot frame: forward
            s -= push * (-nx * sn + ny * c);                           //                 right = -left
            trackOff = off;
        } else {
            tracking = false;
            trackOff = 0;
        }

        // ---------------- position hold (counter hit)
        if (moving || turning || !POSITION_HOLD || !loc.hasPose() || headingBackwards) {
            posLocked = false;
        } else if (!posLocked && loc.getSpeed() < HOLD_ENGAGE_SPEED_IPS) {
            posLocked = true;
            holdX = loc.getOdomX();
            holdY = loc.getOdomY();
        }
        if (posLocked) {
            double ex = holdX - loc.getOdomX(), ey = holdY - loc.getOdomY();    // odometry frame
            double h = loc.getOdomHeading(), c = Math.cos(h), sn = Math.sin(h);
            double exr = ex * c + ey * sn, eyr = -ex * sn + ey * c;            // robot frame (fwd, left)
            double dist = Math.hypot(exr, eyr);
            double fwd = 0, left = 0;
            if (dist > HOLD_DEADBAND_IN) {
                fwd = HOLD_KP_PER_IN * exr - HOLD_KD_PER_IPS * loc.getVx() + HOLD_KS * exr / dist;
                left = HOLD_KP_PER_IN * eyr - HOLD_KD_PER_IPS * loc.getVy() + HOLD_KS * eyr / dist;
            }
            double max = shooting ? HOLD_MAX_POWER_SHOOTING : HOLD_MAX_POWER;
            double mag = Math.hypot(fwd, left);
            if (mag > max) { fwd *= max / mag; left *= max / mag; }
            f = fwd;
            s = -left;
            state = String.format(Locale.US, "HOLDING spot (%.1f in off%s)", dist, shooting ? ", gentle: shooting" : "");
        } else if (tracking && Math.abs(trackOff) >= 0.5) {
            state = String.format(Locale.US, "driver + BACK ONTO LINE (%.1f in off)", Math.abs(trackOff));
        } else {
            state = moving || turning ? (tracking ? "driver (on line)" : "driver")
                    : (headingLocked ? "holding heading" : "settling");
        }

        drive.driveRobotCentric(f, s, turnOut);
    }

    public String getState() { return state; }

    private boolean headingOk(Localizer loc) { return loc.hasHeading() && !headingBackwards && pauseLeftS <= 0; }

    public void addTelemetry(Telemetry t, Localizer loc, Drivetrain drive) {
        t.addData("Drive mode", "%s%s | heading hold %s | counter hit %s%s",
                FIELD_CENTRIC && headingOk(loc) ? "FIELD-centric" : "robot-centric",
                FIELD_CENTRIC && !headingOk(loc) ? (headingBackwards ? " (heading runs BACKWARDS)"
                        : pauseLeftS > 0 ? " (heading hold paused: turned the wrong way)" : " (no heading: Pinpoint not answering)") : "",
                HEADING_HOLD && headingOk(loc) ? "on" : "off",
                POSITION_HOLD && loc.hasPose() && !headingBackwards ? "on"
                        : (POSITION_HOLD ? (loc.hasPose() ? "off" : "off (no position: run the setup)") : "off"),
                POSITION_HOLD && TRACK_HOLD && loc.hasPose() && !headingBackwards ? " (still + driving)" : "");
        if (headingBackwards)
            t.addLine("!! HEADING RUNS BACKWARDS: the hold turned the robot one way, the gyro said the other."
                    + " Is the Pinpoint upside down? Heading hold, field-centric, counter hit OFF. Run 33541 Odometry Setup.");
        t.addData("  now", "%s%s", state, drive.getCapped() > 0
                ? String.format(Locale.US, " | reversal cap on %d motor%s", drive.getCapped(), drive.getCapped() == 1 ? "" : "s") : "");
    }
}
