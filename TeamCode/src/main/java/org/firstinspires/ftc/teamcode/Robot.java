package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.BallGate;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Supply;

import java.util.List;

/**
 * FTC 33541 robot: mecanum drive + intake + supply + PIDF flywheel shooter.
 * Uses only the motors "intake", "supply", "shooter", "LF" / "RF" / "LB" / "RB" and the servo "ballin" (gate). The drive is
 * optional (Drivetrain.isAvailable): without its 4 motors in the configuration the robot still
 * starts, it just can't drive.
 */
public class Robot {

    public final Intake intake;
    public final Supply supply;
    public final Shooter shooter;
    public final Drivetrain drive;
    public final BallGate gate;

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
        shooter = new Shooter(hw);
        drive = new Drivetrain(hw);
        gate = new BallGate(hw);              // ballin goes to its brake position (0) now, at init
    }

    /** Call exactly once at the top of every loop. */
    public void update() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        // Voltage reads are slow and the battery changes slowly: sample a few times a second.
        if (voltageTimer.seconds() > 0.25) {
            voltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }

        shooter.update(voltage);
        gate.setOpen(shooter.isEnabled());    // open while the shooter is on, brake while it is off
    }

    public void stopAll() {
        drive.stop();
        intake.stop();
        supply.stop();
        shooter.stop();
        shooter.update(voltage);
        gate.brake();
    }

    public double getVoltage() {
        return voltage;
    }
}
