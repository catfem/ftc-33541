package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.calib.CalibrationStore;
import org.firstinspires.ftc.teamcode.subsystems.BallCounter;
import org.firstinspires.ftc.teamcode.subsystems.BallSensor;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Supply;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Team 33541 test for the REV Color Sensor V3 "color" at the intake: what it sees, and whether every ball is counted.
 * (Until 22 Dec 2026 this tested the AndyMark sensor.)
 *
 * Controls (gamepad 1):
 *   right trigger - intake + supply in, as in the TeleOp
 *   left trigger  - intake + supply out
 *
 * Every reading goes into /sdcard/FIRST/data/33541_color_<time>.csv.
 */
@TeleOp(name = "33541: Color Sensor Test", group = "33541")
public class ColorSensorTest33541 extends LinearOpMode {

    @Override
    public void runOpMode() {
        CalibrationStore.load();
        BallSensor balls = new BallSensor(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Supply supply = new Supply(hardwareMap);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        telemetry.addData("Balls", balls.getStatus());
        telemetry.addLine("START, then right trigger = INTAKE + SUPPLY RUN, left trigger = reverse.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        String file = balls.startLog(AppUtil.ROBOT_DATA_DIR);
        double nearest = 6, farthest = 0, shownNearest = 6, shownFarthest = 6, sinceT = getRuntime(), rate = 0;
        int readings = 0;
        while (opModeIsActive()) {
            if (gamepad1.right_trigger > 0.2) {
                intake.in();
                supply.intake(battery.getVoltage());
            } else if (gamepad1.left_trigger > 0.2) {
                intake.out();
                supply.reverse();
            } else {
                intake.stop();
                supply.stop();
            }
            balls.update(intake.getPower(), false, true);

            int[] v = balls.getReading();
            double inches = BallCounter.inches(v[0]), sum = Math.max(1, v[1] + v[2] + v[3]);
            nearest = Math.min(nearest, inches);
            farthest = Math.max(farthest, inches);
            if (getRuntime() - sinceT >= 1) {
                rate = (balls.getReadings() - readings) / (getRuntime() - sinceT);
                readings = balls.getReadings();
                shownNearest = nearest;
                shownFarthest = farthest;
                nearest = 6;
                farthest = 0;
                sinceT = getRuntime();
            }

            telemetry.addData("Balls", balls.getStatus());
            telemetry.addData("Last one", balls.getLast());
            telemetry.addData("In front now", balls.isInFront() ? "YES" : "no");
            telemetry.addLine();
            telemetry.addData("Distance", "%.1f in (a ball: less than %.1f)", inches, COLOR_BALL_IN);
            telemetry.addData("  last second", "%.1f to %.1f in", shownNearest, shownFarthest);
            telemetry.addData("Red / green / blue", "%.0f / %.0f / %.0f %%  (light %.0f)",
                    100 * v[1] / sum, 100 * v[2] / sum, 100 * v[3] / sum, sum);
            telemetry.addLine("  pollen about 36 / 52 / 11, red 56 / 23 / 11, blue 14 / 43 / 43");
            telemetry.addData("Readings", "%.0f per second", rate);
            telemetry.addData("Log", file);
            telemetry.update();
        }
        intake.stop();
        supply.stop();
        balls.stopLog();
    }
}
