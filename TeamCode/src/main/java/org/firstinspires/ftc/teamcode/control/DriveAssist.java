package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.web.FieldView;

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
 *    stopped -> its spot and heading are locked; hit from any side (front, back, sides,
 *    corners) it drives back to the spot and turns back to the heading. An off-centre hit also
 *    turns it: the heading hold then gets the power it needs first, the position hold the rest
 *    but at least HOLD_MIN_SHARE.
 *    While a burst is shooting the position hold may use only HOLD_MAX_POWER_SHOOTING, so the
 *    flywheel's battery is not pulled down. A push harder than the tiles' grip (~100 N on a
 *    14 kg robot) slides it anyway; it comes back when the push stops.
 *  Gains: tools/physim/drivesim2d.py (2-D mecanum + Pinpoint + these holds, 5 robots from
 *  11-18 kg, grip 0.8-1.2, loop 6-16 ms; standing hits from every side, while shooting too).
 * Driving is the driver's: any stick input takes over at once, no hold pulls the robot back to a
 * spot or a line, and the driver's commands are never scaled down (the heading hold only keeps
 * the way the robot points while the right stick is released).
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

    private boolean headingLocked = false, posLocked = false;
    private double headingTarget = 0, holdX = 0, holdY = 0;
    private final ElapsedTime turnIdle = new ElapsedTime();
    private final ElapsedTime loopClock = new ElapsedTime();
    private boolean headingBackwards = false;   // the guard tripped: no heading use for this run
    private double runawayS = 0, runawayPeak = 0, pauseLeftS = 0;
    private int runawayStrikes = 0;
    private String state = "driver";

    public void reset() {
        headingLocked = false;
        posLocked = false;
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
            // the heading hold first: the drivetrain shares |f|+|s|+|t| <= 1, so the position
            // hold gets what the turn leaves, but at least HOLD_MIN_SHARE (a hit that turned the
            // robot is turned back first; 1 = shared out equally, as before)
            double room = Math.max(HOLD_MIN_SHARE, 1 - Math.abs(turnOut)), sum = Math.abs(fwd) + Math.abs(left);
            if (sum > room) { fwd *= room / sum; left *= room / sum; }
            f = fwd;
            s = -left;
            state = String.format(Locale.US, "HOLDING spot (%.1f in off%s)", dist, shooting ? ", gentle: shooting" : "");
        } else {
            state = moving || turning ? "driver" : (headingLocked ? "holding heading" : "settling");
        }

        drive.driveRobotCentric(f, s, turnOut);
    }

    public String getState() { return state; }

    /** Hand what the holds hold to the live field views (FieldView), in the field frame. */
    public void publishView(Localizer loc) {
        FieldView.setHold(posLocked, loc.toFieldX(holdX, holdY), loc.toFieldY(holdX, holdY),
                headingLocked, loc.toFieldHeading(headingTarget));
    }

    private boolean headingOk(Localizer loc) { return loc.hasHeading() && !headingBackwards && pauseLeftS <= 0; }

    public void addTelemetry(Telemetry t, Localizer loc, Drivetrain drive) {
        t.addData("Drive mode", "%s%s | heading hold %s | counter hit %s",
                FIELD_CENTRIC && headingOk(loc) ? "FIELD-centric" : "robot-centric",
                FIELD_CENTRIC && !headingOk(loc) ? (headingBackwards ? " (heading runs BACKWARDS)"
                        : pauseLeftS > 0 ? " (heading hold paused: turned the wrong way)" : " (no heading: Pinpoint not answering)") : "",
                HEADING_HOLD && headingOk(loc) ? "on" : "off",
                POSITION_HOLD && loc.hasPose() && !headingBackwards ? "on"
                        : (POSITION_HOLD ? (loc.hasPose() ? "off" : "off (no position: run the setup)") : "off"));
        if (headingBackwards)
            t.addLine("!! HEADING RUNS BACKWARDS: the hold turned the robot one way, the gyro said the other."
                    + " Is the Pinpoint upside down? Heading hold, field-centric, counter hit OFF. Run 33541 Odometry Setup.");
        t.addData("  now", "%s%s", state, drive.getCapped() > 0
                ? String.format(Locale.US, " | reversal cap on %d motor%s", drive.getCapped(), drive.getCapped() == 1 ? "" : "s") : "");
    }
}
