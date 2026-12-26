package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Turns the robot to a heading by controlling its turning SPEED, which the Pinpoint's gyro reports with every read
 * (team idea, 22 Dec 2026). For the heading hold and the auto aim.
 *
 *  1. How fast should it turn now? The further off, the faster, but never faster than it can still brake
 *     (TURN_PER_RAD, TURN_BRAKE, TURN_MAX), plus the rate the target itself turns with.
 *  2. The power for that speed (motor data), corrected by how much too slow or too fast the gyro says it turns (TURN_KP).
 *  3. Still too slow (friction: the wheels need 0.10-0.12 to start, 22 Dec logs): the push grows (TURN_KI, at most
 *     TURN_PUSH_MAX, only while it turns slower than TURN_PUSH_BELOW). It is dropped once the robot is there or turns too fast.
 *  4. Standing within TURN_REST_DEG it rests: no turn power at all, until it is TURN_WAKE_DEG off or something turns it. Before
 *     (logs of 23 Dec) it pushed on for the last 0.1-0.3 deg: 2-3 s of growing push, a jerk, and again, for as long as it stood.
 *
 * Mirrors T_* in tools/physim/drivesim2d.py. No hardware in here: the PC tests run it. Radians, seconds, + = left.
 */
public class TurnLoop {

    private double push = 0;
    private boolean resting = false;

    public void reset() {
        push = 0;
        resting = false;
    }

    /**
     * Once per loop.
     * @param err        still to turn      @param omega  the gyro's turn rate      @param targetRate  how fast the target turns
     * @param mayPush    false: no growing push (the counter hit is pushing: it would turn against a robot in the way)
     * @param mayRest    the robot is not driven and on its spot: it may rest when it is close enough
     * @return turn power, + = left
     */
    public double power(double err, double omega, double targetRate, boolean mayPush, boolean mayRest, double dt) {
        return power(err, omega, targetRate, mayPush, mayRest, TURN_MAX, dt);
    }

    /** ... turning at most this fast (rad/s). */
    public double power(double err, double omega, double targetRate, boolean mayPush, boolean mayRest, double most, double dt) {
        double freeTurn = DRIVE_FREE_RPM * 2 * Math.PI / 60 * DRIVE_WHEEL_RADIUS_MM / DRIVE_TURN_ARM_MM;   // rad/s at full power
        double size = Math.abs(err);
        if (!mayRest || size > Math.toRadians(TURN_WAKE_DEG) || Math.abs(omega) > TURN_WAKE_RATE || Math.abs(targetRate) > TURN_REST_RATE)
            resting = false;
        else if (size <= Math.toRadians(TURN_REST_DEG) && Math.abs(omega) < TURN_REST_RATE)
            resting = true;
        if (resting) {
            push = 0;
            return 0;
        }
        boolean there = size < HEADING_DEADBAND_RAD;
        double want = there ? 0 : Math.signum(err)
                * Math.min(most, Math.min(TURN_PER_RAD * size, Math.sqrt(2 * TURN_BRAKE * size)));
        double tooSlow = want + targetRate - omega;
        double power = (want + targetRate) / freeTurn + TURN_KP * tooSlow + HEADING_KS * Math.signum(want);
        if (there || !mayPush || push * tooSlow < 0 && Math.abs(omega) > 0.15) {
            push = 0;
        } else if (Math.abs(power + push) < 1 && Math.abs(omega) < TURN_PUSH_BELOW) {
            push = Math.max(-TURN_PUSH_MAX, Math.min(TURN_PUSH_MAX, push + TURN_KI * tooSlow * dt));
        }
        return Math.max(-1, Math.min(1, power + push));
    }

    public double power(double err, double omega, double targetRate, boolean mayPush, double dt) {
        return power(err, omega, targetRate, mayPush, false, dt);
    }
}
