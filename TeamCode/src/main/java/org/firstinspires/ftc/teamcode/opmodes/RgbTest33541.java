package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.StatusLight;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/** Shows every sign of the RGB light for 3 s, with what it means. Nothing else moves. */
@TeleOp(name = "33541: RGB Test", group = "33541")
public class RgbTest33541 extends LinearOpMode {

    private static final double EACH_S = 3;

    @Override public void runOpMode() {
        Servo light = hardwareMap.tryGet(Servo.class, SHOT_LIGHT_NAME);
        if (light == null) {
            telemetry.addData("Missing servo", SHOT_LIGHT_NAME);
            telemetry.update();
            waitForStart();
            return;
        }
        StatusLight.Sign[] signs = StatusLight.Sign.values();
        telemetry.addData("Light", light.getConnectionInfo());
        telemetry.addLine("START: every color it uses, 3 s each");
        for (StatusLight.Sign sign : signs) telemetry.addLine(sign.describe());
        telemetry.update();
        waitForStart();
        ElapsedTime clock = new ElapsedTime();
        while (opModeIsActive()) {
            double t = clock.seconds();
            StatusLight.Sign sign = signs[(int) (t / EACH_S) % signs.length];
            light.setPosition(StatusLight.position(sign, t));
            telemetry.addData("Light", light.getConnectionInfo());
            telemetry.addLine(sign.describe());
            telemetry.addData("Servo position", "%.3f", StatusLight.position(sign, t));
            telemetry.update();
            sleep(20);
        }
        light.setPosition(LIGHT_OFF);
    }
}
