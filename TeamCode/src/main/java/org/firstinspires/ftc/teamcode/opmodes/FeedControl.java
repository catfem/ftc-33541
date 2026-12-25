package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.control.IntakeHold;
import org.firstinspires.ftc.teamcode.control.IntakePush;
import org.firstinspires.ftc.teamcode.control.OneButtonShot;
import org.firstinspires.ftc.teamcode.control.WalkingShot;
import org.firstinspires.ftc.teamcode.tuning.BurstController;

import static org.firstinspires.ftc.teamcode.RobotConstants.SHOOTER_NEAR_RPM;

/**
 * Gamepad 1 triggers -> intake + supply, then the burst controller. The same in TeleOp and in
 * the shooter test, so a test burst is exactly a match burst.
 *
 * Buttons since 26 Dec 2026 (team): what the right trigger did is on the left one, reverse on the left bumper.
 *
 *   right trigger  hold: ONE BUTTON for everything (OneButtonShot): shooter on, a burst of the 1 to 4 balls that are in, shooter off.
 *                  Let go = it stops there. The left trigger, still held after it, loads only after it was let go once.
 *   left trigger   shooter OFF: intake + supply forward (loading), the supply slower, its speed held by a
 *                  PID (SUPPLY_INTAKE_RPM). Only here: a burst feeds at full power.
 *                  shooter ON: a burst - the spin-up wait (supply off) until BurstController.startReady
 *                  (the flywheel holds the start speed; model control off: a fixed BURST_SPINUP_DELAY),
 *                  then the supply runs at full power until the trigger is released. The intake helps
 *                  it only for a short push (IntakePush: the last pollen sits between the two), else
 *                  it is off, so the supply and shooter get the power. Per-pollen control
 *                  (BURST_PER_POLLEN): the supply stops while BurstController.holdSupply() (the
 *                  flywheel is not at the next pollen's aim yet, or the pollen being shot likely
 *                  touches the roller: POLLEN_EARLY_STOP), else it never stops or slows. A hold
 *                  that starts in BurstController.update stops the supply in the same loop, and the
 *                  intake with it.
 *                  Shooter switched off in a burst with the trigger still held: both stop, until the
 *                  trigger is released. The flywheel still turns and the gate needs time to close.
 *   left bumper    intake + supply reverse (spit out / unjam).
 *   none           both stand. Only while the robot drives with balls in and the shooter off, and one could roll out, the intake holds them (IntakeHold).
 */
public class FeedControl {

    private final ElapsedTime burstTimer = new ElapsedTime();
    private final IntakePush push = new IntakePush();
    private final IntakeHold hold = new IntakeHold();
    /** The right trigger. */
    public final OneButtonShot oneButton = new OneButtonShot();
    private final ElapsedTime clock = new ElapsedTime();
    private boolean prevShooting = false, started = false, offInBurst = false, walkWaits = false;

    /** This loop: a burst is wanted: the right trigger, or the left one with the shooter on. */
    public boolean shooting;
    /** This loop: still in the spin-up wait. */
    public boolean spinWait;
    /** This loop: the supply is feeding a burst. */
    public boolean feeding;
    /** This loop: the supply motor runs forward (1), is stopped (0) or reverses (-1). For the log. */
    public int supply;

    /** Call once per loop, after the shooter target is set. */
    public void update(Gamepad g, Robot robot, BurstController burst) { update(g, robot, burst, null, false); }

    /** The same with shooting while driving (null: without): waits = the next pollen must wait until the robot is aimed. */
    public void update(Gamepad g, Robot robot, BurstController burst, WalkingShot walk, boolean waits) {
        burst.setWalking(walk != null && walk.isOn(), waits);
        walkWaits = waits;
        boolean held = g.left_trigger > 0.2;
        boolean shoot = oneButton.update(clock.seconds(), g.right_trigger > 0.2, robot.shooter.isEnabled(), feeding && supply == 1,
                burst.getLiveCount(), burst.getBurstsDone());
        if (oneButton.turnsOn()) {                           // as A does
            robot.shooter.setTargetRpm(SHOOTER_NEAR_RPM);
            burst.setPreset(false);
        }
        if (oneButton.turnsOff()) robot.shooter.stop();
        if (oneButton.isBusy()) offInBurst = held;
        else if (!held || robot.shooter.isEnabled()) offInBurst = false;
        else if (prevShooting) offInBurst = true;            // (Auto loads right after its burst: not there)
        update(shoot || held && !offInBurst, g.left_bumper, robot, burst);
    }

    /** The same without a gamepad (Auto): forwardHeld = left trigger, reverseHeld = left bumper. */
    public void update(boolean forwardHeld, boolean reverseHeld, Robot robot, BurstController burst) {
        shooting = forwardHeld && robot.shooter.isEnabled();
        // The spin-up wait counts from when a burst is asked for: the trigger pressed with the
        // shooter on, or the shooter turned on while the trigger is already held (loading).
        // Counting from the trigger alone let a long load use up BURST_READY_MAX_S, and the supply
        // then fed a flywheel that was still spinning up (PR #1 review).
        if (shooting && !prevShooting) burstTimer.reset();
        prevShooting = shooting;
        if (!shooting) {
            started = false;
            push.reset();
        }
        // Once the supply has started, the burst keeps going until the trigger is released.
        if (shooting && !started && !walkWaits && burst.startReady(burstTimer.seconds(), robot.shooter.getTargetRpm())) started = true;
        spinWait = shooting && !started;
        double keep = hold.update(clock.seconds(), !forwardHeld && !reverseHeld && !robot.shooter.isEnabled(), robot.balls.size(),
                robot.drive.getPowerForward(), robot.localizer.getVx(), robot.localizer.getVy(), robot.localizer.getOmega());
        robot.balls.setKeeping(keep > 0);
        feeding = shooting && !spinWait;
        if (spinWait) {
            robot.intake.stop();
            robot.supply.stop();
            supply = 0;
        } else if (feeding && burst.holdSupply()) {
            stopBoth(robot, burst);           // per-pollen: hold the next pollen for its aim
        } else if (feeding) {
            robot.supply.feed();              // full power until the trigger is released
            supply = 1;
            pushIntake(robot, burst, true);
        } else if (forwardHeld) {
            robot.intake.in();            // loading (shooter off)
            robot.supply.intake(robot.getVoltage());
            supply = 1;
        } else if (reverseHeld) {
            robot.intake.out();
            robot.supply.reverse();
            supply = -1;
        } else {
            robot.intake.setPower(keep);
            robot.supply.stop();
            supply = 0;
        }
        burst.update(robot.shooter, feeding, shooting);
        robot.balls.setFired(burst.getGone());
        // A hold that starts this loop (likely touch / sure hit) stops the supply now, not one loop
        // (~10 ms of supply travel) later: the next pollen must stay back from the roller.
        if (feeding && supply == 1 && burst.holdSupply()) stopBoth(robot, burst);
    }

    private void stopBoth(Robot robot, BurstController burst) {
        robot.supply.stop();
        supply = 0;
        pushIntake(robot, burst, false);
    }

    private void pushIntake(Robot robot, BurstController burst, boolean supplyRuns) {
        robot.intake.setPower(push.update(burstTimer.seconds(), supplyRuns, burst.getNextBall()));
    }

    /** Seconds since the burst was asked for (a trigger held with the shooter on). */
    public double sinceTrigger() {
        return burstTimer.seconds();
    }
}
