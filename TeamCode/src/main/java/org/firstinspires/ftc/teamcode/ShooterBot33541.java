package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subsystems.BallServos;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.BotShooter;

/**
 * Team 33541 shooter bot. A latches a motor stop. Release the controls, then press RB
 * to re-arm. The shooter stays off until a new B press. Servos hold their positions.
 *
 * NOT ON THE DRIVER STATION since 23 Dec 2026: at START it sends the gate servo "ballin" (BallServos, reversed) to the far end of
 * its travel. That was right for the old gate; the arm of now only has room from 0 (closed) to ~0.2-0.25. "33541 TeleOp" does
 * everything this does. To use it again: new BallServos positions first, then remove @Disabled.
 */
@Disabled
@TeleOp(name = "33541: Shooter Bot", group = "33541")
public class ShooterBot33541 extends LinearOpMode {
    private static final int TELEMETRY_MS = 200;

    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap);
        BotShooter shooter = new BotShooter(hardwareMap);
        Feeder feeder = new Feeder(hardwareMap);
        BallServos servos = new BallServos(hardwareMap);
        DriverControls controls = new DriverControls();

        telemetry.setMsTransmissionInterval(TELEMETRY_MS);
        telemetry.addLine("33541 Shooter Bot - press START");
        telemetry.addLine("A = latch motor stop | neutral + new RB press = re-arm");
        shooter.showProfile(telemetry);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        long nextReport = 0;
        boolean lastStopped = false;
        try {
            while (opModeIsActive()) {
                if (!controls.read(gamepad1)) {
                    stopMotors(drive, shooter, feeder);
                } else {
                    Gamepad now = controls.current;
                    Gamepad last = controls.previous;
                    int up = now.dpad_up && !last.dpad_up ? 1 : 0;
                    int down = now.dpad_down && !last.dpad_down ? 1 : 0;
                    shooter.adjustTarget(up - down);
                    if (now.b && !last.b) shooter.toggle();

                    drive.drive(controls.forward(), controls.strafe(), controls.turn());
                    shooter.update();
                    feeder.update(controls.feed(), controls.reverse(), shooter.isReady());
                    servos.update(now.y && !last.y, now.x && !last.x);
                }

                long timeMs = System.nanoTime() / 1_000_000L;
                if (timeMs >= nextReport || controls.stopped() != lastStopped) {
                    controls.report(telemetry);
                    telemetry.addLine("Sticks=drive  RT=feed when READY  LT=reverse  B=shooter");
                    telemetry.addLine("D-pad up/down=RPM  Y=blocker  X=flowers");
                    shooter.report(telemetry);
                    feeder.report(telemetry);
                    servos.report(telemetry);
                    drive.report(telemetry);
                    telemetry.update();
                    nextReport = timeMs + TELEMETRY_MS;
                    lastStopped = controls.stopped();
                }
            }
        } finally {
            stopMotors(drive, shooter, feeder);
        }
    }

    private static void stopMotors(MecanumDrive drive, BotShooter shooter, Feeder feeder) {
        drive.stop();
        feeder.stop();
        shooter.stop();
    }
}
