package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Keeps the last pollen in while the robot drives (team, 25 Dec 2026): nothing holds it between the intake and the supply, and when the robot
 * drove off backwards with the intake stopped, the 4th one rolled out. It was still counted, and the next burst had only 3.
 *
 *  - The intake is at the front, so a ball rolls out when the robot brakes, backs up, turns fast or drives sideways: then the intake
 *    turns slowly inwards, and a little longer. Fast ahead it stops at once: that keeps them in anyway, and a 5th ball may lie there (G407).
 *  - Only slowly: the battery is the drive's. If the 4th one gets out all the same, the color sensor corrects the count (BallCounter).
 *
 * Only with balls in and the shooter off: with the shooter on the gate is open, and the push would shove the line into the flywheel.
 * Plain Java, tested in IntakeHoldTest.
 */
public class IntakeHold {

    private double holdUntil = -1;

    /**
     * Every loop. now: s; balls: inside (0 also when nobody counts them); allowed: nothing else runs and the shooter is off;
     * power: the drive's power forward (-1 to 1); forward, left: the robot's speed (in/s); turn: rad/s.
     * @return the intake's power
     */
    public double update(double now, boolean allowed, int balls, double power, double forward, double left, double turn) {
        if (!allowed || balls <= 0 || INTAKE_HOLD_POWER <= 0) {
            holdUntil = -1;
            return 0;
        }
        if (rollsOut(power, forward, left, turn)) holdUntil = now + INTAKE_HOLD_S;
        else if (forward > INTAKE_HOLD_SIDE_IPS && forward > Math.abs(left)) holdUntil = -1;    // fast ahead: a 5th ball may lie there
        return now < holdUntil ? INTAKE_HOLD_POWER : 0;
    }

    /** Can a ball roll out of the front now? The drive's power says it before the speed does. */
    static boolean rollsOut(double power, double forward, double left, double turn) {
        return power * ODO_PREDICT_FORWARD_IPS < forward - INTAKE_HOLD_IPS || forward < -INTAKE_HOLD_IPS
                || Math.abs(turn) > INTAKE_HOLD_TURN
                || Math.abs(left) > INTAKE_HOLD_SIDE_IPS && forward < Math.abs(left);
    }
}
