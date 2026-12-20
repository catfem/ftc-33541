package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.tuning.ShooterCalibrator;
import org.firstinspires.ftc.teamcode.tuning.ShooterGainStore;
import org.firstinspires.ftc.teamcode.tuning.ShooterLog;

import java.io.File;

/**
 * CALIBRATE FROM LATEST LOG - moves nothing. Finds the newest
 * /sdcard/FIRST/data/33541_shooter_*.csv (from "33541 Shooter Test + Log" or any logged run),
 * shows what it would calibrate on INIT, and applies + saves it when you press START.
 * Stop instead of START = nothing changes.
 */
@TeleOp(name = "33541 Calibrate from latest log", group = "33541")
public class ShooterCalibrate33541 extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        ShooterGainStore.load();   // keep everything else that is saved

        File latest = ShooterLog.latest(AppUtil.ROBOT_DATA_DIR);
        if (latest == null) {
            telemetry.addLine("No 33541_shooter_*.csv log in /sdcard/FIRST/data.");
            telemetry.addLine("Run \"33541 Shooter Test + Log\" first.");
            telemetry.update();
            waitForStart();
            return;
        }
        ShooterCalibrator.Result r = ShooterCalibrator.calibrate(latest);
        if (r.error != null) {
            telemetry.addLine("Can't calibrate " + latest.getName() + ": " + r.error);
        } else {
            for (String line : r.lines) telemetry.addLine(line);
            telemetry.addLine();
            telemetry.addLine("START = apply + save.   STOP = cancel.");
        }
        telemetry.update();
        waitForStart();
        if (!opModeIsActive() || r.error != null) return;

        String applied = ShooterCalibrator.apply(r);
        while (opModeIsActive()) {
            for (String line : r.lines) telemetry.addLine(line);
            telemetry.addLine();
            telemetry.addLine(applied);
            telemetry.update();
            sleep(200);
        }
    }
}
