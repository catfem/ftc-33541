package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.BotShooter;

/** Check each wheel independently and count encoder ticks with no commanded shooter power. */
@TeleOp(name = "33541: Hardware Check", group = "33541")
public class HardwareCheck33541 extends LinearOpMode {
    private static final double TEST_POWER = 0.15;

    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap);
        BotShooter shooter = new BotShooter(hardwareMap);
        DriverControls controls = new DriverControls();
        telemetry.addLine("Support chassis with wheels clear before START");
        telemetry.addLine("Hold LB + one selector. Release LB or press A to stop.");
        shooter.showProfile(telemetry);
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        int reference = shooter.encoderTicks();
        boolean bumperReleased = false;
        long nextReport = 0;
        try {
            while (opModeIsActive()) {
                boolean enabled = controls.read(gamepad1);
                Gamepad pad = controls.current;
                if (!pad.left_bumper) bumperReleased = true;
                boolean lf = pad.dpad_left;
                boolean rf = pad.dpad_right;
                boolean lb = pad.x;
                boolean rb = pad.b;
                int count = (lf ? 1 : 0) + (rf ? 1 : 0) + (lb ? 1 : 0) + (rb ? 1 : 0);
                if (enabled && bumperReleased && pad.left_bumper && count == 1 && !pad.y) {
                    drive.setPowers(lf ? TEST_POWER : 0, lb ? TEST_POWER : 0,
                            rf ? TEST_POWER : 0, rb ? TEST_POWER : 0);
                } else {
                    drive.stop();
                }
                if (enabled && !pad.left_bumper && pad.y && !controls.previous.y) {
                    reference = shooter.encoderTicks();
                }

                long timeMs = System.nanoTime() / 1_000_000L;
                if (timeMs >= nextReport) {
                    controls.report(telemetry);
                    telemetry.addLine(bumperReleased ? "Hold LB + one selector. Release LB to stop."
                            : "Release LB before selecting a wheel.");
                    telemetry.addLine("D-pad left=LF  right=RF  X=left back  B=right back");
                    drive.report(telemetry);
                    shooter.showProfile(telemetry);
                    telemetry.addData("Shooter ticks (Y to zero)", shooter.encoderTicks() - reference);
                    telemetry.update();
                    nextReport = timeMs + 200;
                }
            }
        } finally {
            drive.stop();
            shooter.stop();
        }
    }
}
