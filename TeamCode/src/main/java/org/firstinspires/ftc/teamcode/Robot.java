package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.calib.CalibrationStore;
import org.firstinspires.ftc.teamcode.control.FeedMotor;
import org.firstinspires.ftc.teamcode.subsystems.BallCounter;
import org.firstinspires.ftc.teamcode.subsystems.BallGate;
import org.firstinspires.ftc.teamcode.subsystems.BallSensor;
import org.firstinspires.ftc.teamcode.subsystems.BatteryWatch;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Flowers;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShotLight;
import org.firstinspires.ftc.teamcode.subsystems.StatusLight;
import org.firstinspires.ftc.teamcode.subsystems.Supply;

import java.util.List;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * FTC 33541 robot: mecanum drive + intake + supply + PIDF flywheel shooter + localization.
 * Uses only the motors "intake", "supply", "shooter", "LF" / "RF" / "LB" / "RB", the servo
 * "ballin" (gate), the goBILDA Pinpoint "pinpoint" (pods + heading) and an optional Limelight
 * "limelight", plus the optional servos "rgb", "flower1", "flower2" and color sensor "color". The drive is
 * optional (Drivetrain.isAvailable): without its 4 motors in the configuration the robot still
 * starts, it just can't drive.
 *
 * Battery voltage (20 Dec 2026): read every VOLT_PERIOD_SHOOTING_S (20 ms) while the shooter is
 * on, every VOLT_PERIOD_S (0.25 s) otherwise, and between reads corrected by BATTERY_OHMS x the
 * change in the current the robot can see (drive motors from the odometry, flywheel from its
 * speed). Before, one read every 0.25 s: a drive reversal's sag reached the shooter up to 0.25 s
 * late, and the stale low reading then over-powered it after the sag was gone.
 */
public class Robot {

    public final Intake intake;
    public final Supply supply;
    public final Shooter shooter;
    public final Drivetrain drive;
    public final BallGate gate;
    public final Flowers flowers;
    public final BallSensor balls;
    public final Localizer localizer;
    public final ShotLight shotLight;
    public final StatusLight light;

    private final List<LynxModule> hubs;
    private final VoltageSensor voltageSensor;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double voltage = 12.0;        // best estimate this loop (what everything uses)
    private double voltRead = 12.0;       // last real reading
    private final FeedMotor supplyMotor = new FeedMotor(), intakeMotor = new FeedMotor();
    private double ampsAtRead = 0;        // current the robot could see at that reading
    private int voltReads = 0;
    private final BatteryWatch battery = new BatteryWatch();

    public Robot(HardwareMap hw) {
        CalibrationStore.load();              // first: the parts below use its numbers
        hubs = hw.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            // One bulk read per loop instead of one read per sensor call -> faster loops, better PIDF.
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        voltageSensor = hw.voltageSensor.iterator().next();
        voltage = voltRead = voltageSensor.getVoltage();

        intake = new Intake(hw);
        supply = new Supply(hw);
        shooter = new Shooter(hw);
        drive = new Drivetrain(hw);
        gate = new BallGate(hw);              // ballin goes to its brake position (closed) now, at init
        flowers = new Flowers(hw);            // flower1 / flower2, if configured: still until START
        balls = new BallSensor(hw);           // "color" at the intake, if configured
        localizer = new Localizer(hw);
        shotLight = new ShotLight();
        light = new StatusLight(hw);          // "rgb", if configured
    }

    /** Between INIT and START: reads the position and the battery (once a second), moves nothing. */
    public void look() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        localizer.update();
        double now = System.nanoTime() / 1e9;
        battery.load(now, 0);
        if (voltageTimer.seconds() < 1) return;
        voltageTimer.reset();
        double v = voltageSensor.getVoltage();
        if (v <= 1) return;
        voltage = voltRead = v;
        battery.reading(now, v);
        light.setBatteryLow(battery.isLow());
    }

    /** Call exactly once at the top of every loop. */
    public void update() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        localizer.setDrivePower(drive.getPowerForward(), drive.getPowerLeft(), voltage);   // since the last loop
        localizer.update();
        drive.setGroundSpeed(localizer.getVx(), localizer.getVy(), localizer.getOmega(), voltage,
                localizer.hasPose() && localizer.isDirectionOk());

        // Battery: a read is a separate hub command (~3-4 ms), so read often only while the
        // shooter needs it, and carry the reading with the currents the robot can see.
        double now = System.nanoTime() / 1e9;
        supplyMotor.update(now, supply.getPower(), voltage);
        intakeMotor.update(now, intake.getPower(), voltage);
        double ampsNow = drive.batteryAmps(voltage) + shooter.batteryAmps(voltage) + supplyMotor.amps() + intakeMotor.amps();
        battery.load(now, ampsNow);
        double period = shooter.isEnabled() ? VOLT_PERIOD_SHOOTING_S : VOLT_PERIOD_S;
        if (voltageTimer.seconds() >= period) {
            double v = voltageSensor.getVoltage();
            if (v > 1) {
                voltRead = v;
                ampsAtRead = ampsNow;
                voltReads++;
                battery.reading(now, v);
            }
            voltageTimer.reset();
        }
        voltage = VOLT_PREDICT
                ? Range.clip(voltRead - BATTERY_OHMS * (ampsNow - ampsAtRead), 6.0, 15.0)
                : voltRead;

        shooter.update(voltage);
        gate.update(shooter.isEnabled(), intake.getPower() > 0);    // open while the shooter is on, brake while it is off
        localizer.setArmsDown(flowers.isDown());
        flowers.update();                     // the first loop after START: both up (0), then released
        // The push in a burst moves a ball that is counted already, and a burst has the hub to itself: the sensor rests.
        balls.update(shooter.isEnabled() ? Math.min(0, intake.getPower()) : intake.getPower(), shooter.isEnabled());
    }

    /** Every loop, after shotLight.update(): the light's color for what matters most now. atSpeed: the flywheel is ready, or a burst runs. */
    public void showLight(boolean atSpeed) {
        light.setBatteryLow(battery.isLow());
        light.update(shotLight.getSign(), balls.size(), hasWrongNectar(), shooter.isEnabled(), atSpeed, supply.isStuck());
    }

    /** The opponent's nectar is in the robot (G408). */
    public boolean hasWrongNectar() {
        return balls.has(shotLight.isBlueAlliance() ? BallCounter.Ball.RED : BallCounter.Ball.BLUE);
    }

    public void stopAll() {
        drive.stop();
        localizer.stop();
        intake.stop();
        supply.stop();
        shooter.stop();
        shooter.update(voltage);
        gate.brake();
    }

    /** Battery volts this loop (last reading, corrected for current changes since). */
    public double getVoltage() {
        return voltage;
    }

    /** Nearly empty (BatteryWatch), and what it gives at rest (V, NaN = not seen yet). */
    public boolean isBatteryLow() { return battery.isLow(); }
    public double getRestVoltage() { return battery.getRest(); }

    /** The last real battery reading. */
    public double getVoltageRead() {
        return voltRead;
    }

    /** Battery current the robot can see: drive (from odometry) + flywheel, A. */
    public double getKnownAmps() {
        return drive.batteryAmps(voltage) + shooter.batteryAmps(voltage);
    }
}
