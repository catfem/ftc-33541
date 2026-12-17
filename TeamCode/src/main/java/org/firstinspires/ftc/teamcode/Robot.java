package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Supply;

import java.util.List;

/**
 * FTC 33541 test robot: intake + supply + PIDF flywheel shooter.
 * No drivetrain. Uses only the motors "intake", "supply" and "shooter".
 */
public class Robot {

    public final Intake intake;
    public final Supply supply;
    public final Shooter shooter;

    private final List<LynxModule> hubs;
    private final VoltageSensor voltageSensor;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double voltage = 12.0;

    public Robot(HardwareMap hw) {
        hubs = hw.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            // One bulk read per loop instead of one read per sensor call -> faster loops, better PIDF.
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        voltageSensor = hw.voltageSensor.iterator().next();
        voltage = voltageSensor.getVoltage();

        intake = new Intake(hw);
        supply = new Supply(hw);
        supply.setVoltage(voltage);
        shooter = new Shooter(hw);
    }

    /** Call exactly once at the top of every loop. */
    public void update() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        // Voltage reads are slow and the battery changes slowly: sample a few times a second.
        if (voltageTimer.seconds() > 0.25) {
            voltage = voltageSensor.getVoltage();
            voltageTimer.reset();
            supply.setVoltage(voltage);
        }

        shooter.update(voltage);
    }

    public void stopAll() {
        intake.stop();
        supply.stop();
        shooter.stop();
        shooter.update(voltage);
    }

    public double getVoltage() {
        return voltage;
    }
}
