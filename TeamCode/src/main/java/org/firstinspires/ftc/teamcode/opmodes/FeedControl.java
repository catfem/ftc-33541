package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.tuning.BurstController;

import static org.firstinspires.ftc.teamcode.RobotConstants.BURST_SPINUP_DELAY;

/**
 * Gamepad 1 triggers -> intake + supply, then the burst controller. The same in TeleOp and in
 * the shooter test, so a test burst is exactly a match burst.
 *
 *   right trigger  shooter OFF: intake + supply forward (loading).
 *                  shooter ON: a burst - a fixed BURST_SPINUP_DELAY wait (supply off, no RPM check),
 *                  then ONLY the supply runs (intake off, so the supply and shooter get the power),
 *                  with the short stops before pollen 3 and 4 (BurstController.holdLastPollen).
 *   left trigger   intake + supply reverse (spit out / unjam).
 */
public class FeedControl {

    private final ElapsedTime burstTimer = new ElapsedTime();
    private boolean prevForward = false;

    /** This loop: right trigger held with the shooter on. */
    public boolean shooting;
    /** This loop: still in the spin-up wait. */
    public boolean spinWait;
    /** This loop: the supply is feeding a burst (also during its short stops). */
    public boolean feeding;

    /** Call once per loop, after the shooter target is set. */
    public void update(Gamepad g, Robot robot, BurstController burst) {
        boolean forwardHeld = g.right_trigger > 0.2;
        boolean reverseHeld = g.left_trigger > 0.2;
        if (forwardHeld && !prevForward) burstTimer.reset();   // trigger just pressed
        prevForward = forwardHeld;

        shooting = forwardHeld && robot.shooter.isEnabled();
        spinWait = shooting && burstTimer.seconds() < BURST_SPINUP_DELAY;
        feeding = shooting && !spinWait;
        if (spinWait || (feeding && burst.holdLastPollen())) {
            robot.intake.stop();
            robot.supply.stop();
        } else if (feeding) {
            robot.intake.stop();
            robot.supply.feed();          // constant speed (battery-compensated)
        } else if (forwardHeld) {
            robot.intake.in();            // loading (shooter off)
            robot.supply.feed();
        } else if (reverseHeld) {
            robot.intake.out();
            robot.supply.reverse();
        } else {
            robot.intake.stop();
            robot.supply.stop();
        }
        burst.update(robot.shooter, feeding, shooting);
    }

    /** Seconds left in the spin-up wait. */
    public double spinWaitLeft() {
        return Math.max(0, BURST_SPINUP_DELAY - burstTimer.seconds());
    }
}
