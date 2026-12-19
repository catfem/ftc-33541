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
 *  - Heading hold (HEADING_HOLD, Pinpoint gyro): right stick turns; released, the robot keeps the heading
 *    it settles at (bumps, uneven wheels and shots can't turn it).
 *  - Position hold, the "counter hit" (POSITION_HOLD, pods + gyro, needs the setup): sticks released and the robot
 *    stopped -> its spot is locked; pushed off it, it drives back. While a burst is shooting
 *    it may use only HOLD_MAX_POWER_SHOOTING, so the flywheel's battery is not pulled down.
 *    A push harder than the tiles' grip (~100 N on a 14 kg robot) slides it anyway; it comes
 *    back when the push stops.
 * Any stick input takes over at once: the driver's commands are never scaled down.
 *
 * Backwards-heading guard: without the setup nobody has checked that the Pinpoint is the right
 * way up. Upside down, its heading runs backwards and the heading hold would turn the robot
 * further and further the wrong way. So: if the hold pushes hard one way (RUNAWAY_CMD) while the
 * gyro says the robot turns fast the OTHER way (RUNAWAY_OMEGA) for RUNAWAY_S, the heading is
 * taken as backwards - but only if the turn did NOT slow down meanwhile (the hold braking a
 * fast turn also pushes against it, and slows it). Then heading hold, field-centric and counter
 * hit switch off for the rest of the run and telemetry says so.
 */
public class DriveAssist {

    private static final double RUNAWAY_CMD = 0.4, RUNAWAY_OMEGA = 1.5, RUNAWAY_S = 0.3;

    private boolean headingLocked = false, posLocked = false;
    private double headingTarget = 0, holdX = 0, holdY = 0;
    private final ElapsedTime turnIdle = new ElapsedTime();
    private final ElapsedTime loopClock = new ElapsedTime();
    private boolean headingBackwards = false;   // the guard tripped: no heading use for this run
    private double runawayS = 0, runawayW0 = 0;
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
        boolean headingOk = loc.hasHeading() && !headingBackwards;
        boolean moving = forward != 0 || strafe != 0;
        boolean turning = turn != 0;

        // ---------------- heading hold
        double turnOut = turn;
        if (turning || !HEADING_HOLD || !headingOk) {
            headingLocked = false;
            turnIdle.reset();
        } else {
            if (!headingLocked && (turnIdle.seconds() >= HEADING_HOLD_DELAY_S || Math.abs(loc.getOmega()) < 0.3)) {
                headingLocked = true;
                headingTarget = loc.getOdomHeading();
            }
            if (headingLocked) {
                double err = Localizer.wrap(headingTarget - loc.getOdomHeading());   // + = must turn left
                double ccw = Math.abs(err) < HEADING_DEADBAND_RAD ? -HEADING_KD * loc.getOmega()
                        : HEADING_KP * err - HEADING_KD * loc.getOmega() + HEADING_KS * Math.signum(err);
                turnOut = Math.max(-1, Math.min(1, -ccw));                            // + = clockwise
                // guard: pushing hard one way, gyro says turning fast the other way
                double cmdCcw = -turnOut;
                if (Math.abs(cmdCcw) >= RUNAWAY_CMD && loc.getOmega() * Math.signum(cmdCcw) <= -RUNAWAY_OMEGA) {
                    if (runawayS == 0) runawayW0 = Math.abs(loc.getOmega());
                    runawayS += dt;
                    if (runawayS >= RUNAWAY_S && Math.abs(loc.getOmega()) < 0.8 * runawayW0) {
                        runawayS = 0;                  // it slowed down: the hold was braking a turn
                    } else if (runawayS >= RUNAWAY_S) {
                        headingBackwards = true;
                        headingLocked = false;
                        turnOut = 0;
                        RobotLog.ww("33541", "Heading hold pushed %+.2f but the gyro turned %+.1f rad/s the other way"
                                + " for %.2f s: heading runs backwards (Pinpoint upside down?). Heading hold, field-centric"
                                + " and counter hit OFF for this run.", cmdCcw, loc.getOmega(), runawayS);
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
            f = fwd;
            s = -left;
            state = String.format(Locale.US, "HOLDING spot (%.1f in off%s)", dist, shooting ? ", gentle: shooting" : "");
        } else {
            state = moving || turning ? "driver" : (headingLocked ? "holding heading" : "settling");
        }

        drive.driveRobotCentric(f, s, turnOut);
    }

    public String getState() { return state; }

    private boolean headingOk(Localizer loc) { return loc.hasHeading() && !headingBackwards; }

    public void addTelemetry(Telemetry t, Localizer loc, Drivetrain drive) {
        t.addData("Drive mode", "%s%s | heading hold %s | counter hit %s",
                FIELD_CENTRIC && headingOk(loc) ? "FIELD-centric" : "robot-centric",
                FIELD_CENTRIC && !headingOk(loc) ? (headingBackwards ? " (heading runs BACKWARDS)" : " (no heading: Pinpoint not answering)") : "",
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
