package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.tuning.BurstController;

/**
 * Gamepad 1 triggers -> intake + supply, then the burst controller. The same in TeleOp and in
 * the shooter test, so a test burst is exactly a match burst.
 *
 *   right trigger  shooter OFF: intake + supply forward (loading).
 *                  shooter ON: a burst - the spin-up wait (supply off) until BurstController.startReady
 *                  (aimed burst: the flywheel holds the start speed; else a fixed BURST_SPINUP_DELAY),
 *                  then ONLY the supply runs (intake off, so the supply and shooter get the power),
 *                  with the stops before pollen 3 and 4 (BurstController.holdLastPollen), or,
 *                  nonstop feed (RobotConstants.BURST_NONSTOP), slower from pollen 1 on and no stops,
 *                  or the fast burst (RobotConstants.BURST_FAST): no spin-up wait once the flywheel is
 *                  near its start speed, supply at full power, no stops.
 *   left trigger   intake + supply reverse (spit out / unjam).
 */
public class FeedControl {

    private final ElapsedTime burstTimer = new ElapsedTime();
    private boolean prevForward = false, started = false;

    /** This loop: right trigger held with the shooter on. */
    public boolean shooting;
    /** This loop: still in the spin-up wait. */
    public boolean spinWait;
    /** This loop: the supply is feeding a burst (also during its short stops). */
    public boolean feeding;
    /** This loop: the supply motor runs forward (1), slow (2: nonstop feed), is stopped (0) or reverses (-1). For the log. */
    public int supply;

    /** Call once per loop, after the shooter target is set. */
    public void update(Gamepad g, Robot robot, BurstController burst) {
        update(g.right_trigger > 0.2, g.left_trigger > 0.2, robot, burst);
    }

    /** The same without a gamepad (Auto): forwardHeld = right trigger, reverseHeld = left trigger. */
    public void update(boolean forwardHeld, boolean reverseHeld, Robot robot, BurstController burst) {
        if (forwardHeld && !prevForward) burstTimer.reset();   // trigger just pressed
        prevForward = forwardHeld;

        shooting = forwardHeld && robot.shooter.isEnabled();
        if (!shooting) started = false;
        // Once the supply has started, the burst keeps going until the trigger is released.
        if (shooting && !started && burst.startReady(burstTimer.seconds())) started = true;
        spinWait = shooting && !started;
        feeding = shooting && !spinWait;
        if (spinWait || (feeding && burst.holdLastPollen())) {
            robot.intake.stop();
            robot.supply.stop();
            supply = 0;
        } else if (feeding) {
            robot.intake.stop();
            double f = burst.supplySpeed();   // 1, or slower after pollen 1 in the nonstop feed
            if (burst.supplyFullPower()) robot.supply.feedFullPower();   // fast burst
            else robot.supply.feed(f);        // constant speed (battery-compensated)
            supply = f < 1 ? 2 : 1;
        } else if (forwardHeld) {
            robot.intake.in();            // loading (shooter off)
            robot.supply.feed();
            supply = 1;
        } else if (reverseHeld) {
            robot.intake.out();
            robot.supply.reverse();
            supply = -1;
        } else {
            robot.intake.stop();
            robot.supply.stop();
            supply = 0;
        }
        burst.update(robot.shooter, feeding, shooting);
    }

    /** Seconds since the right trigger was pressed. */
    public double sinceTrigger() {
        return burstTimer.seconds();
    }
}
