package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.tuning.OdometryStore;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Where the robot is: 2 dead-wheel pods + IMU, corrected by an optional Limelight 3A.
 *
 * Odometry (inches, radians, counter-clockwise +): every loop the two pods' counts (free: they
 * come in the bulk read) and the IMU heading give the move of the turning centre,
 *     forward = forward pod + turn x ODO_FORWARD_LEFT_MM
 *     left    = sideways pod - turn x ODO_SIDEWAYS_AHEAD_MM
 * turned onto the field with the arc formula. The IMU is an I2C read (~2 ms), so it is read
 * every IMU_PERIOD_S and the heading is carried on with the last turn rate in between.
 *
 * Frames:
 *  - odometry frame: (0, 0, 0) = where the robot started, facing +x. Smooth, never jumps:
 *    the position hold and the heading hold use it.
 *  - field frame: the odometry frame moved / turned onto the field by Limelight AprilTag fixes
 *    (FTC field coordinates, centre = 0, inches). Without a Limelight it IS the odometry frame.
 *  - driver frame: forward = the way the robot faced at the start or at the last "forward here"
 *    (gamepad 1 back). Field-centric driving uses this one.
 *
 * Limelight (optional): a fix is used only when the robot moves slower than LL_MAX_SPEED_IPS and
 * turns slower than LL_MAX_TURN_RADPS. It is compared with the odometry pose AT THE TIME THE
 * PICTURE WAS TAKEN (pose history), and LL_GAIN_* of the difference is applied, so the Limelight's
 * delay and noise don't shake the pose. The first fix (2+ tags) puts the robot on the field.
 */
public class Localizer {

    private final IMU imu;
    private final Limelight3A limelight;
    private final DcMotorEx fwdPod, sidePod;
    private final ElapsedTime clock = new ElapsedTime();
    private final boolean setUp;

    // IMU
    private double imuYaw = 0, imuRate = 0, imuReadT = -1, lastRawYaw = Double.NaN;
    private double heading = 0, lastHeading = 0;
    private int imuFailures = 0;

    // odometry pose (odometry frame) and robot-frame speeds
    private double ox = 0, oy = 0;
    private double vx = 0, vy = 0, omega = 0;
    private int lastFwd, lastSide;
    private double lastT = 0;

    // field frame = rotate(odometry, fieldRot) + (fx, fy)
    private double fieldRot = 0, fx = 0, fy = 0;
    private boolean onField = false;
    private int llFixes = 0;
    private long lastLlStamp = Long.MIN_VALUE;
    private String llInfo = "no fix yet";

    // driver frame
    private double driverZero = 0;

    // pose history for the Limelight's delay
    private static final int HIST = 128;
    private final double[] hT = new double[HIST], hX = new double[HIST], hY = new double[HIST], hH = new double[HIST];
    private int hN = 0, hHead = 0;

    public Localizer(HardwareMap hw) {
        setUp = OdometryStore.load();

        IMU i = hw.tryGet(IMU.class, IMU_NAME);
        if (i != null) {
            try {
                i.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                        IMU_LOGO_UP ? RevHubOrientationOnRobot.LogoFacingDirection.UP
                                    : RevHubOrientationOnRobot.LogoFacingDirection.DOWN,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
                i.resetYaw();
            } catch (RuntimeException e) {
                i = null;
            }
        }
        imu = i;

        fwdPod = setUp ? drivePort(hw, ODO_FORWARD_PORT) : null;
        sidePod = setUp ? drivePort(hw, ODO_SIDEWAYS_PORT) : null;
        if (fwdPod != null && sidePod != null) {
            lastFwd = fwdPod.getCurrentPosition();
            lastSide = sidePod.getCurrentPosition();
        }

        Limelight3A ll = hw.tryGet(Limelight3A.class, LIMELIGHT_NAME);
        if (ll != null) {
            try {
                ll.setPollRateHz(100);
                ll.pipelineSwitch(LIMELIGHT_PIPELINE);
                ll.start();
            } catch (RuntimeException e) {
                ll = null;
            }
        }
        limelight = ll;
        clock.reset();
    }

    /** Only the 4 drive motor names (they are in the configuration) can carry a pod. */
    public static DcMotorEx drivePort(HardwareMap hw, String name) {
        if (!(FRONT_LEFT.equals(name) || FRONT_RIGHT.equals(name) || BACK_LEFT.equals(name) || BACK_RIGHT.equals(name)))
            return null;
        return hw.tryGet(DcMotorEx.class, name);
    }

    // ------------------------------------------------------------------ loop

    /** Call once per loop, after the bulk cache has been cleared. */
    public void update() {
        double now = clock.seconds();
        double dt = now - lastT;
        lastT = now;

        // ---------------- heading
        if (imu != null && (imuReadT < 0 || now - imuReadT >= IMU_PERIOD_S)) readImu(now);
        if (imuReadT >= 0) heading = imuYaw + imuRate * Math.min(now - imuReadT, 0.1);
        double dTh = heading - lastHeading;
        lastHeading = heading;
        omega = imuRate;

        // ---------------- odometry
        if (hasOdometry()) {
            int f = fwdPod.getCurrentPosition(), s = sidePod.getCurrentPosition();
            double dPar = ODO_FORWARD_SIGN * (f - lastFwd) / ODO_TICKS_PER_MM / 25.4;
            double dPerp = ODO_SIDEWAYS_SIGN * (s - lastSide) / ODO_TICKS_PER_MM / 25.4;
            lastFwd = f;
            lastSide = s;
            double dx = dPar + dTh * ODO_FORWARD_LEFT_MM / 25.4;     // robot frame, turning centre
            double dy = dPerp - dTh * ODO_SIDEWAYS_AHEAD_MM / 25.4;
            double a, b;                                             // arc (pose exponential)
            if (Math.abs(dTh) < 1e-6) { a = 1 - dTh * dTh / 6; b = dTh / 2; }
            else { a = Math.sin(dTh) / dTh; b = (1 - Math.cos(dTh)) / dTh; }
            double fx_ = a * dx - b * dy, fy_ = b * dx + a * dy;
            double h0 = heading - dTh, c = Math.cos(h0), sn = Math.sin(h0);
            ox += fx_ * c - fy_ * sn;
            oy += fx_ * sn + fy_ * c;
            if (dt > 1e-4 && dt < 0.2) {
                vx += 0.5 * (dx / dt - vx);
                vy += 0.5 * (dy / dt - vy);
            }
            remember(now);
        }

        // ---------------- Limelight
        if (limelight != null) useLimelight(now);
    }

    private void readImu(double now) {
        double raw;
        try {
            raw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        } catch (RuntimeException e) {
            imuFailures++;
            return;
        }
        if (Double.isNaN(raw)) { imuFailures++; return; }
        if (Double.isNaN(lastRawYaw)) lastRawYaw = raw;
        double prevYaw = imuYaw, prevT = imuReadT;
        imuYaw += IMU_SIGN * wrap(raw - lastRawYaw);
        lastRawYaw = raw;
        imuReadT = now;
        if (prevT >= 0 && now - prevT > 1e-3) imuRate += 0.6 * ((imuYaw - prevYaw) / (now - prevT) - imuRate);
    }

    private void remember(double now) {
        hT[hHead] = now; hX[hHead] = ox; hY[hHead] = oy; hH[hHead] = heading;
        hHead = (hHead + 1) % HIST;
        if (hN < HIST) hN++;
    }

    /** Odometry pose at time t (closest stored loop), or the newest if t is older than the history. */
    private int historyIndex(double t) {
        int best = (hHead - 1 + HIST) % HIST;
        for (int k = 1; k <= hN; k++) {
            int i = (hHead - k + HIST) % HIST;
            best = i;
            if (hT[i] <= t) break;
        }
        return best;
    }

    private void useLimelight(double now) {
        if (onField) limelight.updateRobotOrientation(Math.toDegrees(getHeading()));
        LLResult r;
        try {
            r = limelight.getLatestResult();
        } catch (RuntimeException e) {
            return;
        }
        if (r == null || !r.isValid()) return;
        long stamp = r.getControlHubTimeStampNanos();
        if (stamp == lastLlStamp) return;
        lastLlStamp = stamp;
        int tags = r.getBotposeTagCount();
        if (tags < 1 || !hasOdometry()) return;
        if (Math.hypot(vx, vy) > LL_MAX_SPEED_IPS || Math.abs(omega) > LL_MAX_TURN_RADPS) return;

        Pose3D mt1 = r.getBotpose();
        Pose3D p = onField ? r.getBotpose_MT2() : mt1;
        if (p == null || mt1 == null) return;
        double px = p.getPosition().toUnit(DistanceUnit.INCH).x;
        double py = p.getPosition().toUnit(DistanceUnit.INCH).y;
        double pyaw = mt1.getOrientation().getYaw(AngleUnit.RADIANS);
        if (Double.isNaN(px) || Double.isNaN(py) || (px == 0 && py == 0)) return;

        double ageS = (r.getStaleness() + r.getCaptureLatency() + r.getTargetingLatency()) / 1000.0;
        int k = historyIndex(now - ageS);
        double hx = hX[k], hy = hY[k], hh = hH[k];

        if (!onField) {
            if (tags < 2) return;                       // first fix: 2+ tags (a one-tag yaw is weak)
            setFieldRotation(pyaw - hh);
            double c = Math.cos(fieldRot), s = Math.sin(fieldRot);
            fx = px - (hx * c - hy * s);
            fy = py - (hx * s + hy * c);
            onField = true;
        } else {
            double c = Math.cos(fieldRot), s = Math.sin(fieldRot);
            double ex = px - (hx * c - hy * s + fx), ey = py - (hx * s + hy * c + fy);
            double g = tags >= 2 ? LL_GAIN_MULTI_TAG : LL_GAIN_ONE_TAG;
            fx += g * ex;
            fy += g * ey;
            if (tags >= 2) setFieldRotation(fieldRot + LL_HEADING_GAIN * wrap(pyaw - (hh + fieldRot)));
        }
        llFixes++;
        llInfo = String.format(Locale.US, "%d tag%s, %.0f ms old, fix %d", tags, tags == 1 ? "" : "s",
                ageS * 1000, llFixes);
    }

    /** Turn the field frame without moving the robot's current field position. */
    private void setFieldRotation(double rot) {
        double c0 = Math.cos(fieldRot), s0 = Math.sin(fieldRot);
        double nowX = ox * c0 - oy * s0 + fx, nowY = ox * s0 + oy * c0 + fy;
        fieldRot = rot;
        double c = Math.cos(fieldRot), s = Math.sin(fieldRot);
        fx = nowX - (ox * c - oy * s);
        fy = nowY - (ox * s + oy * c);
    }

    // ------------------------------------------------------------------ commands

    /** "Forward here": field-centric forward = the way the robot faces now. */
    public void resetDriverForward() { driverZero = heading; }

    // ------------------------------------------------------------------ state

    public boolean hasImu()       { return imu != null && imuReadT >= 0; }
    public boolean hasOdometry()  { return fwdPod != null && sidePod != null; }
    /** Position AND heading known (pods set up + IMU working): the position hold needs this. */
    public boolean hasPose()      { return hasOdometry() && hasImu(); }
    public boolean hasLimelight() { return limelight != null; }
    public boolean isOnField()    { return onField; }
    public boolean isSetUp()      { return setUp; }

    /** Odometry frame (smooth): x, y in inches, heading in radians (counter-clockwise +). */
    public double getOdomX()       { return ox; }
    public double getOdomY()       { return oy; }
    public double getOdomHeading() { return heading; }
    /** Field frame (Limelight-corrected when it has seen tags). */
    public double getX()       { return ox * Math.cos(fieldRot) - oy * Math.sin(fieldRot) + fx; }
    public double getY()       { return ox * Math.sin(fieldRot) + oy * Math.cos(fieldRot) + fy; }
    public double getHeading() { return wrap(heading + fieldRot); }
    /** Heading from the driver's "forward" (field-centric driving). */
    public double getDriverHeading() { return wrap(heading - driverZero); }
    /** Robot-frame speeds of the turning centre: forward and left in in/s, turn rate rad/s (CCW +). */
    public double getVx()    { return vx; }
    public double getVy()    { return vy; }
    public double getOmega() { return omega; }
    public double getSpeed() { return Math.hypot(vx, vy); }

    public String describe() {
        String odo = hasOdometry()
                ? String.format(Locale.US, "pods %s (fwd) + %s (side)", ODO_FORWARD_PORT, ODO_SIDEWAYS_PORT)
                : (setUp ? "pods: port names not drive motors" : "NO POSITION: run '33541 Odometry Setup'");
        String gyro = imu != null ? "IMU ok" : "NO IMU '" + IMU_NAME + "' in config: no field-centric";
        String ll = limelight != null ? "Limelight on" : "no Limelight";
        return odo + " | " + gyro + " | " + ll;
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Pose", hasOdometry()
                ? String.format(Locale.US, "x %.1f  y %.1f in  heading %.1f deg  %s", getX(), getY(),
                        Math.toDegrees(getHeading()), onField ? "(FIELD)" : "(from start)")
                : String.format(Locale.US, "heading %.1f deg (no position: pods not set up)",
                        Math.toDegrees(getHeading())));
        if (limelight != null) t.addData("Limelight", llInfo);
        if (imuFailures > 0) t.addData("IMU", "%d failed reads", imuFailures);
    }

    /**
     * A small map: the 144 x 144 in field as 24 x 12 characters (6 in x 12 in each), the robot
     * drawn as an arrow the way it faces. Field frame: x to the right, y up.
     */
    public void addMap(Telemetry t) {
        if (!hasOdometry()) return;
        final int cols = 24, rows = 12;
        int c = (int) Math.floor((getX() + 72) / 6.0);
        int r = (int) Math.floor((72 - getY()) / 12.0);
        char arrow = arrowFor(getHeading());
        StringBuilder sb = new StringBuilder();
        sb.append('+');
        for (int i = 0; i < cols; i++) sb.append('-');
        sb.append("+\n");
        for (int row = 0; row < rows; row++) {
            sb.append('|');
            for (int col = 0; col < cols; col++) {
                if (row == r && col == c) sb.append(arrow);
                else if (row == rows / 2 && col == cols / 2) sb.append('+');
                else sb.append('.');
            }
            sb.append("|\n");
        }
        sb.append('+');
        for (int i = 0; i < cols; i++) sb.append('-');
        sb.append('+');
        if (c < 0 || c >= cols || r < 0 || r >= rows) sb.append("\n(robot off the map)");
        t.addLine(sb.toString());
    }

    private static char arrowFor(double h) {
        double d = Math.toDegrees(wrap(h));
        if (d > -45 && d <= 45) return '>';
        if (d > 45 && d <= 135) return '^';
        if (d > -135 && d <= -45) return 'v';
        return '<';
    }

    public static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    public void stop() {
        if (limelight != null) {
            try { limelight.stop(); } catch (RuntimeException ignored) { }
        }
    }
}
