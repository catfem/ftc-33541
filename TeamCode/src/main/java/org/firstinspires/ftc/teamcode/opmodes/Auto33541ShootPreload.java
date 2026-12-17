package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Starter auto (no drivetrain): spin up, then shoot the preloaded pollen.
 * Fixed times (no RPM check): AUTO_SPINUP_TIME, then AUTO_FEED_TIME, in RobotConstants.
 */
@Autonomous(name = "33541 Auto: Shoot Preload", group = "33541")
public class Auto33541ShootPreload extends LinearOpMode {

    private enum State { SPIN_UP, FEED, DONE }

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);

        telemetry.addLine("33541 Auto ready: Shoot Preload");
        telemetry.update();
        waitForStart();

        State state = State.SPIN_UP;
        ElapsedTime stateTimer = new ElapsedTime();
        robot.shooter.setTargetRpm(SHOOTER_AUTO_RPM);

        while (opModeIsActive() && state != State.DONE) {
            robot.update();

            switch (state) {
                case SPIN_UP:
                    // Flywheel starts from rest in auto, so this is longer than the TeleOp 0.5 s.
                    if (stateTimer.seconds() > AUTO_SPINUP_TIME) {
                        state = State.FEED;
                        stateTimer.reset();
                    }
                    break;

                case FEED:
                    robot.intake.stop();   // intake off while shooting: power for supply + shooter
                    robot.supply.feed();

                    if (stateTimer.seconds() > AUTO_FEED_TIME) state = State.DONE;
                    break;

                default:
                    break;
            }

            telemetry.addData("State", state);
            telemetry.addData("Shooter", "%.0f / %.0f rpm",
                    robot.shooter.getTargetRpm(), robot.shooter.getCurrentRpm());
            telemetry.update();
        }

        robot.stopAll();
    }
}
