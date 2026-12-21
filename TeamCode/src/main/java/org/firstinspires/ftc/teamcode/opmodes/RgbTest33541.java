package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/** Exercise only the goBILDA indicator, independently of localization and shooter settings. */
@TeleOp(name = "33541: RGB Test", group = "33541")
public class RgbTest33541 extends LinearOpMode {
    @Override public void runOpMode() {
        Servo light = hardwareMap.tryGet(Servo.class, SHOT_LIGHT_NAME);
        if (light == null) {
            telemetry.addData("Missing servo", SHOT_LIGHT_NAME);
            telemetry.update();
            waitForStart();
            return;
        }
        String[] names = {"RED", "YELLOW", "GREEN"};
        double[] positions = {LIGHT_RED, LIGHT_YELLOW, LIGHT_GREEN};
        telemetry.addData("Indicator", light.getConnectionInfo());
        telemetry.addLine("START cycles red, yellow, green every 2 seconds.");
        telemetry.update();
        waitForStart();
        try {
            int index = 0;
            while (opModeIsActive()) {
                light.setPosition(positions[index]);
                telemetry.addData("Indicator", light.getConnectionInfo());
                telemetry.addData("Command", "%s (%.3f)", names[index], positions[index]);
                telemetry.update();
                sleep(2000);
                index = (index + 1) % positions.length;
            }
        } finally {
            light.setPosition(LIGHT_OFF);
        }
    }
}
