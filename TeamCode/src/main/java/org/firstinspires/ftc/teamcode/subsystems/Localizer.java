package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.kauailabs.NavxMicroNavigationSensor;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.usb.RobotUsbDevice;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.tuning.OdometryStore;

import java.util.List;
import java.util.Locale;
import java.util.Set;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Where the robot is: 2 goBILDA 4-bar pods on a goBILDA Pinpoint (I2C), corrected by an
 * optional Limelight 3A.
 *
 * The Pinpoint reads both pods and its own gyro ~1500 times a second and works out the pose of
 * the turning centre itself (it needs the pods' offsets and directions: the "33541 Odometry
 * Setup" OpMode measures them). Reading it is an I2C read (~1-2 ms), so it is read every
 * ODO_PERIOD_S and the pose is carried on with the last speeds in between. The Pinpoint is found
 * by its TYPE in the configuration, whatever its name.
 *
 * Backup gyro: the navX Micro "gyro". While the Pinpoint works it is read every
 * GYRO_CHECK_PERIOD_S and kept lined up with the Pinpoint's heading (telemetry warns if the two
 * drift apart). If the Pinpoint stops answering or its gyro faults, the heading comes from the
 * navX (read every GYRO_PERIOD_S): field-centric and the heading hold keep working, the position
 * and counter hit stop. The navX is used only after the setup checked which way it turns.
 *
 * Frames:
 *  - odometry frame: (0, 0, 0) = where the robot was at init, facing +x. Smooth, never jumps:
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

    private final GoBildaPinpointDriver pinpoint;
    private final String pinpointName;
    /** Configured but nothing answered on its I2C bus at init: not touched again this run. */
    private final String pinpointSilent, gyroSilent;
    private final NavxMicroNavigationSensor gyro;
    private final Limelight3A limelight;
    private final ElapsedTime clock = new ElapsedTime();
    private final boolean setUp;

    // Pinpoint: last read (odometry frame) and the speeds from consecutive reads
    private double ppX = 0, ppY = 0, ppH = 0, ppReadT = -1, ppTryT = -1;
    private double ppVx = 0, ppVy = 0, ppW = 0;          // field (odometry) frame, in/s and rad/s
    private GoBildaPinpointDriver.DeviceStatus ppStatus = GoBildaPinpointDriver.DeviceStatus.NOT_READY;
    private boolean ppReady = false;
    private int ppFailures = 0;

    private boolean ppOk = false;                        // read recently, READY

    // navX backup gyro: gyroYaw + gyroOffset = odometry-frame heading
    private double gyroYaw = 0, gyroRate = 0, gyroReadT = -1, gyroTryT = -1, gyroLastRaw = Double.NaN;
    private double gyroOffset = 0, gyroOffset0 = Double.NaN;
    private boolean gyroCalDone = false, gyroFresh = false;
    private int gyroFailures = 0;

    // pose now (odometry frame) and robot-frame speeds
    private double heading = 0;
    private double ox = 0, oy = 0;
    private double vx = 0, vy = 0, omega = 0;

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

        // A configured I2C device that doesn't answer is checked ONCE here and then left alone:
        // reading a silent device over and over hung the Control Hub (19 Dec 13:22 hub time).
        GoBildaPinpointDriver pp = findPinpoint(hw);
        String silent = null;
        if (pp != null && !pinpointAnswers(pp)) {
            silent = "'" + nameOf(hw, pp) + "' (" + pp.getConnectionInfo() + ")";
            pp = null;
        }
        pinpointSilent = silent;
        if (pp != null) {
            try {
                configure(pp, ODO_FORWARD_SIGN, ODO_SIDEWAYS_SIGN, ODO_FORWARD_LEFT_MM, ODO_SIDEWAYS_AHEAD_MM);
                pp.resetPosAndIMU();          // robot still for ~0.25 s at init: the gyro calibrates
            } catch (RuntimeException e) {
                pp = null;
            }
        }
        pinpoint = pp;
        pinpointName = pp != null ? nameOf(hw, pp) : "";

        NavxMicroNavigationSensor g = hw.tryGet(NavxMicroNavigationSensor.class, GYRO_NAME);
        gyroSilent = g != null && !navxAnswers(g) ? "'" + GYRO_NAME + "' (" + g.getConnectionInfo() + ")" : null;
        gyro = gyroSilent == null ? g : null;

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

    /** The configuration's goBILDA Pinpoint, found by type (any name), or null. */
    public static GoBildaPinpointDriver findPinpoint(HardwareMap hw) {
        List<GoBildaPinpointDriver> all = hw.getAll(GoBildaPinpointDriver.class);
        return all.isEmpty() ? null : all.get(0);
    }

    /** One read: does the Pinpoint answer? (version 0 = nothing answered on its I2C bus) */
    public static boolean pinpointAnswers(GoBildaPinpointDriver pp) {
        try {
            return pp.getDeviceVersion() != 0;
        } catch (RuntimeException e) {
            return false;
        }
    }

    /** One read: does the navX answer? (firmware 0.0 = nothing answered on its I2C bus) */
    public static boolean navxAnswers(NavxMicroNavigationSensor g) {
        try {
            RobotUsbDevice.FirmwareVersion v = g.getFirmwareVersion();
            return v.majorVersion != 0 || v.minorVersion != 0;
        } catch (RuntimeException e) {
            return false;
        }
    }

    public static String nameOf(HardwareMap hw, HardwareDevice d) {
        Set<String> names = hw.getNamesOf(d);
        return names.isEmpty() ? "?" : names.iterator().next();
    }

    /** Pods: goBILDA 4-bar; X port = forward pod, Y port = sideways pod. Offsets in mm (left +, ahead +). */
    public static void configure(GoBildaPinpointDriver pp, double fwdSign, double sideSign, double leftMm, double aheadMm) {
        pp.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pp.setEncoderDirections(
                fwdSign >= 0 ? GoBildaPinpointDriver.EncoderDirection.FORWARD : GoBildaPinpointDriver.EncoderDirection.REVERSED,
                sideSign >= 0 ? GoBildaPinpointDriver.EncoderDirection.FORWARD : GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pp.setOffsets(leftMm, aheadMm, DistanceUnit.MM);
    }

    // ------------------------------------------------------------------ loop

    /** Call once per loop, after the bulk cache has been cleared. */
    public void update() {
        double now = clock.seconds();

        if (pinpoint != null) {
            // stopped answering (cable out?): back off to 1 read a second instead of 50
            double period = ppReady || now < 2.0 ? ODO_PERIOD_S : 1.0;
            if (ppTryT < 0 || now - ppTryT >= period) readPinpoint(now);
            ppOk = ppReady && ppReadT >= 0 && now - ppReadT < 0.25;
        }
        gyroFresh = false;
        if (gyroUsable()) {
            double period = ppOk ? GYRO_CHECK_PERIOD_S : GYRO_PERIOD_S;
            if (gyroTryT < 0 || now - gyroTryT >= period) readGyro(now);
        }

        if (ppOk) {
            double age = Math.min(now - ppReadT, 0.1);         // carried on with the last speeds
            heading = ppH + ppW * age;
            ox = ppX + ppVx * age;
            oy = ppY + ppVy * age;
            omega = ppW;
            double c = Math.cos(heading), sn = Math.sin(heading);
            vx = ppVx * c + ppVy * sn;                           // robot frame: forward, left
            vy = -ppVx * sn + ppVy * c;
            if (hasOdometry()) remember(now);
            // keep the navX lined up (only when turning slowly: the two reads are a few ms apart)
            if (gyroFresh && Math.abs(omega) < 0.5) {
                gyroOffset = heading - gyroYaw;
                if (Double.isNaN(gyroOffset0)) gyroOffset0 = gyroOffset;
            }
        } else if (gyroReadT >= 0) {                             // Pinpoint down: navX heading
            heading = gyroYaw + gyroOffset + gyroRate * Math.min(now - gyroReadT, 0.1);
            omega = gyroRate;
            vx = 0;
            vy = 0;
        }

        if (limelight != null) useLimelight(now);
    }

    private void readPinpoint(double now) {
        double x, y, h;
        ppTryT = now;
        try {
            pinpoint.update();
            ppStatus = pinpoint.getDeviceStatus();
            x = pinpoint.getPosX(DistanceUnit.INCH);
            y = pinpoint.getPosY(DistanceUnit.INCH);
            h = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
        } catch (RuntimeException e) {
            ppFailures++;
            return;
        }
        if (ppStatus == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) { ppFailures++; return; }
        ppReady = ppStatus == GoBildaPinpointDriver.DeviceStatus.READY;
        if (Double.isNaN(x) || Double.isNaN(y) || Double.isNaN(h)) { ppFailures++; return; }
        if (ppReadT >= 0) {
            double dt = now - ppReadT;
            if (dt > 1e-3 && dt < 0.2) {                         // speeds from the pose change
                ppVx += 0.6 * ((x - ppX) / dt - ppVx);
                ppVy += 0.6 * ((y - ppY) / dt - ppVy);
                ppW  += 0.6 * ((h - ppH) / dt - ppW);
            }
        }
        ppX = x; ppY = y; ppH = h;
        ppReadT = now;
    }

    /** The navX is in the configuration and the setup checked which way it turns. */
    private boolean gyroUsable() { return gyro != null && setUp && GYRO_SIGN != 0; }

    private void readGyro(double now) {
        double raw;
        gyroTryT = now;
        try {
            if (!gyroCalDone) {                                  // navX calibrates after power-up
                if (gyro.isCalibrating()) { gyroReadT = -1; return; }
                gyroCalDone = true;
            }
            raw = gyro.getAngularOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.RADIANS).firstAngle;
        } catch (RuntimeException e) {
            gyroFailures++;
            return;
        }
        if (Double.isNaN(raw)) { gyroFailures++; return; }
        if (Double.isNaN(gyroLastRaw)) gyroLastRaw = raw;
        double prevYaw = gyroYaw, prevT = gyroReadT;
        gyroYaw += GYRO_SIGN * wrap(raw - gyroLastRaw);
        gyroLastRaw = raw;
        gyroReadT = now;
        gyroFresh = true;
        if (prevT >= 0 && now - prevT > 1e-3 && now - prevT < 0.5)
            gyroRate += 0.6 * ((gyroYaw - prevYaw) / (now - prevT) - gyroRate);
    }

    /** How far the Pinpoint's and the navX's headings have drifted apart since they were first lined up (deg). */
    public double getGyroDisagreeDeg() {
        return Double.isNaN(gyroOffset0) ? 0 : Math.toDegrees(wrap(gyroOffset - gyroOffset0));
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

    /**
     * Heading known (after the setup): the Pinpoint's gyro, or the navX while the Pinpoint is
     * down. Field-centric and the heading hold need this.
     */
    public boolean hasHeading()   { return setUp && (ppOk || (gyroUsable() && gyroReadT >= 0)); }
    /** Position known: Pinpoint answering and READY, and the setup saved (directions checked). */
    public boolean hasOdometry()  { return pinpoint != null && setUp && ppOk; }
    /** Position AND heading known: the position hold needs this. */
    public boolean hasPose()      { return hasOdometry() && hasHeading(); }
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
        String odo;
        if (pinpointSilent != null)
            odo = "NO POSITION: Pinpoint " + pinpointSilent + " does NOT ANSWER - check its plug and that the configuration has the hub and I2C bus it is plugged into";
        else if (pinpoint == null)
            odo = "NO POSITION: no goBILDA Pinpoint in the configuration (pods can't be read from an I2C port without one)";
        else if (!setUp)
            odo = "Pinpoint '" + pinpointName + "' found - NO POSITION until '33541 Odometry Setup' is run";
        else
            odo = "Pinpoint '" + pinpointName + "' (pods + gyro)";
        String g = gyroSilent != null ? " | navX " + gyroSilent + " does NOT ANSWER (plug / hub / I2C bus)"
                : gyro == null ? " | no navX '" + GYRO_NAME + "'"
                : (GYRO_SIGN != 0 && setUp ? " | navX '" + GYRO_NAME + "' backup" : " | navX '" + GYRO_NAME + "' not used (setup didn't pass it)");
        String ll = limelight != null ? " | Limelight on" : " | no Limelight";
        return odo + g + ll;
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Pose", hasOdometry()
                ? String.format(Locale.US, "x %.1f  y %.1f in  heading %.1f deg  %s", getX(), getY(),
                        Math.toDegrees(getHeading()), onField ? "(FIELD)" : "(from start)")
                : String.format(Locale.US, "heading %.1f deg (no position)", Math.toDegrees(getHeading())));
        if (pinpoint != null && !ppReady) t.addData("Pinpoint", "%s%s", ppStatus,
                setUp ? "" : " (setup not run)");
        if (limelight != null) t.addData("Limelight", llInfo);
        if (ppFailures > 0) t.addData("Pinpoint", "%d failed reads", ppFailures);
        if (pinpoint != null && setUp && !ppOk && gyroUsable() && gyroReadT >= 0)
            t.addData("Heading", "from the navX (Pinpoint down: no position, no counter hit)");
        if (Math.abs(getGyroDisagreeDeg()) > GYRO_WARN_DEG)
            t.addData("Gyros", "Pinpoint and navX differ by %.1f deg", getGyroDisagreeDeg());
        if (gyroFailures > 0) t.addData("navX", "%d failed reads", gyroFailures);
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
