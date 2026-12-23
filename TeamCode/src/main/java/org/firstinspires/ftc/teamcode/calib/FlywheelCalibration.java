package org.firstinspires.ftc.teamcode.calib;

import org.firstinspires.ftc.teamcode.control.FlywheelModel;
import org.firstinspires.ftc.teamcode.tuning.ShooterCalibrator;
import org.firstinspires.ftc.teamcode.tuning.ShooterLog;

import java.io.File;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * The flywheel without pollen: steps of power, like the "Shooter Test". The motor and the wheel from ShooterCalibrator (the same log, the same
 * fit), and how it slows down without power. It writes a normal shooter log, so pull-logs.ps1 copies it too.
 */
public final class FlywheelCalibration extends Part {

    /** The shooter motor, with its normal update(): one power for this loop. */
    public interface Flywheel {
        void power(double power);
        double getRpm();
        double getVolts();
    }

    /** {power, seconds} */
    private static final double[][] STEPS = {{0.35, 1.5}, {0.60, 1.5}, {0.85, 1.5}, {1.00, 2.0}, {0, 3.0}, {1.00, 1.5}, {0.50, 1.5}, {0.75, 1.5}};

    private final Flywheel wheel;
    private final File dir;
    private ShooterLog log;
    private int step = 0;
    private double startT, stepT, loggedT, restVolts, lowVolts;
    private boolean running = false;
    /** Slowing down: sums for a line through (rpm, rpm/s). */
    private double n, sx, sy, sxx, sxy, fromT, fromRpm;

    /** The motor and the wheel, and seconds / rpm of slowing down (NaN: not clear). */
    ShooterCalibrator.Result model;
    double coastTau = Double.NaN, coastFloor = Double.NaN;

    public FlywheelCalibration(Flywheel wheel, File dir) {
        super("Flywheel", "");
        this.wheel = wheel;
        this.dir = dir;
    }

    @Override protected void rest(double t) {
        wheel.power(0);
        if (!running) return;
        running = false;                                 // let go in the middle: from the start again, in a new log
        log.close();
        //noinspection ResultOfMethodCallIgnored
        log.getFile().delete();
    }

    @Override protected boolean run(double t) {
        if (!running) {
            running = true;
            log = new ShooterLog(dir);
            step = 0;
            startT = stepT = t;
            loggedT = -1;
            restVolts = lowVolts = wheel.getVolts();
            n = sx = sy = sxx = sxy = 0;
            fromT = Double.NaN;
        }
        if (t - stepT > STEPS[step][1]) {
            stepT = t;
            if (++step == STEPS.length) return finish();
        }
        double power = STEPS[step][0];
        wheel.power(power);
        double rpm = wheel.getRpm(), volts = wheel.getVolts();
        lowVolts = Math.min(lowVolts, volts);
        if (t - loggedT >= 0.004) {                       // faster, the log's times would not tell its lines apart
            loggedT = t;
            log.log(t - startT, "CAL", power, volts, rpm, SHOOTER_NEAR_RPM, false, 0, 0, Double.NaN, Double.NaN, false, 0, 0);
        }
        if (step == 1 && t - stepT > 1.2 && rpm < 300) {
            running = false;                              // its log stays
            wheel.power(0);
            log.close();
            return fail(say("%.0f%% power, but only %.0f rpm: its power, its encoder cable, or something rubs", 100 * power, rpm));
        }
        if (power == 0 && t - stepT > 0.3) slowing(t, rpm);
        show(say("no balls in it! %.0f%% power, %.0f rpm, %.1f V   (%d of %d)", 100 * power, rpm, volts, step + 1, STEPS.length));
        return false;
    }

    private void slowing(double t, double rpm) {
        if (Double.isNaN(fromT)) {
            fromT = t;
            fromRpm = rpm;
        } else if (t - fromT >= 0.15) {
            double x = (rpm + fromRpm) / 2, y = (rpm - fromRpm) / (t - fromT);
            n++; sx += x; sy += y; sxx += x * x; sxy += x * y;
            fromT = t;
            fromRpm = rpm;
        }
    }

    private boolean finish() {
        running = false;                                  // its log stays
        wheel.power(0);
        log.close();
        double slope = (n * sxy - sx * sy) / (n * sxx - sx * sx), at0 = (sy - slope * sx) / n;      // rpm/s = (floor - rpm) / tau
        if (n > 8 && slope < -0.1) {
            coastTau = -1 / slope;
            coastFloor = at0 * coastTau;
        }
        model = ShooterCalibrator.calibrate(log.getFile());
        if (model.error != null) return fail(model.error);
        if (model.windows < 30) return fail("too few readings: measure again");
        if (!model.modelOk) return fail(say("not believable: %.2f s, %.0f rpm at most, friction %.3f. Does something rub?", model.tau, model.freeRpm, model.friction));
        return done(say("%.0f rpm at most, %.2f s to get there, friction %.3f. The battery dropped %.1f V", model.freeRpm, model.tau, model.friction, restVolts - lowVolts));
    }

    /** The robot's model now and the new one: worth changing? */
    boolean isNews() {
        FlywheelModel now = new FlywheelModel();
        return Math.abs(model.freeRpm / now.freeRpm() - 1) > 0.015 || Math.abs(model.tau / now.tau() - 1) > 0.05 || Math.abs(model.friction - now.frictionPower()) > 0.01;
    }
}
