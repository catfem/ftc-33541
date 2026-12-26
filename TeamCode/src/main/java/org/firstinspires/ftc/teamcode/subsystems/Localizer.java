package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.tuning.CameraStore;
import org.firstinspires.ftc.teamcode.tuning.OdometryStore;
import org.firstinspires.ftc.teamcode.web.FieldStart;
import org.firstinspires.ftc.teamcode.web.FieldView;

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
 * Setup" OpMode measures them). A read takes ~10 ms, so a thread reads it every ODO_PERIOD_S
 * (PinpointReader) and the pose is carried on with the last speeds in between. The Pinpoint is
 * found by its TYPE in the configuration, whatever its name.
 *
 * The counter hit doesn't use the position on the field but what the pods counted (PodCount); see HoldSpot.
 *
 * The position is what the pods counted, plus two corrections (team, 22 Dec 2026: "our site is not perfect"):
 *  - PositionBlend: the pods weighed against where the motors should have moved the robot. Only where a pod can't
 *    be right (off the floor on a bump, or counting nothing one way) the prediction counts.
 *  - FieldWalls: pushing against a wall, or being beyond one, says where the robot really is.
 * With an old or rough setup the first metres driven show which way each pod counts (PodDirections).
 *
 * Heading = the Pinpoint's own gyro (no other gyro is used). It works without the setup (the
 * gyro zeroes itself at INIT, robot still); the position needs the setup. If the Pinpoint stops
 * answering, the heading is lost too: field-centric falls back to robot-centric and the holds stop.
 *
 * Frames:
 *  - odometry frame: (0, 0, 0) = where the robot was at init, facing +x. Smooth, never jumps:
 *    the position hold and the heading hold use it.
 *  - field frame: the odometry frame moved / turned onto the field by the hive's tags (FieldFix;
 *    FTC field coordinates, centre = 0, inches). Until they were seen it IS the odometry frame.
 *    The camera is trusted for the place, also of the start; the heading is the gyro's (one picture's heading is off by up to 5 deg).
 *  - driver frame: forward = the way the robot faced at the start or at the last "forward here"
 *    (gamepad 2 left trigger + back). Field-centric driving uses this one.
 *
 * Limelight (optional): it sees the AprilTags under the hive's raised cell. The Limelight's own field position is NOT used:
 * it needs a map with every tag in one place, and these move when the hive tips. HiveTags works out from their height
 * whether the cell is up, and so where the robot is. A picture is used only when it is sure (FieldFix.doubt), the robot moves slower than
 * LL_MAX_SPEED_IPS and turns slower than LL_MAX_TURN_RADPS, and is compared with the odometry pose AT THE TIME
 * IT WAS TAKEN (pose history). While it sees the tags the walls don't correct (FieldWalls), LL_WALLS_AFTER_S later they do.
 */
public class Localizer {

    private final GoBildaPinpointDriver pp;              // null: none in the configuration
    private final String pinpointName;
    private PinpointReader pinpoint = null;              // null: none, or nothing has answered on its I2C bus yet (askAgain)
    private double askedT;
    private final Limelight3A limelight;
    private final CameraRest cameraRest;
    private final ElapsedTime clock = new ElapsedTime();
    private final boolean setUp;

    // Pinpoint: last read (odometry frame) and the speeds from consecutive reads
    private double ppX = 0, ppY = 0, ppH = 0, ppReadT = -1;
    private double ppVx = 0, ppVy = 0, ppW = 0;          // field (odometry) frame, in/s and rad/s
    private double ppOwnVx = 0, ppOwnVy = 0;             // the Pinpoint's own speeds (its frame, in/s)
    private String ppStatus = "NOT_READY";
    private boolean ppReady = false;
    private int ppNumber = 0;                            // of the last reading used

    private boolean ppOk = false;                        // read recently, READY

    private final PodDirections pods;
    private final PodCount count = new PodCount();
    private double impossibleT = -9;                     // the position's last leap
    private double powerForward = 0, powerLeft = 0, volts = NOMINAL_VOLTAGE;
    private final PositionBlend blend = new PositionBlend();
    private FieldWalls walls = null;                     // from the first drive on: until then the start can be set
    private double leapX = 0, leapY = 0;                 // the Pinpoint's position leapt by this much
    private boolean sayWall = false;
    private int wallsSaid = 0;
    private boolean driven = false;

    // pose now (odometry frame) and robot-frame speeds
    private double heading = 0;
    private double ox = 0, oy = 0;
    private double vx = 0, vy = 0, omega = 0;

    // field frame = the odometry frame as the hive's tags place it
    private final FieldFix fix = new FieldFix();
    private final HiveTags tags = new HiveTags();
    private double fixT = -9, tagsT = -9;                // the last picture that counted, and the last one with tags
    private int pictures = 0;                            // with hive tags in them
    private double wallButtonT = -1;
    private double[] camera = {Double.NaN, Double.NaN, Double.NaN, Double.NaN, 0};
    private boolean everDriven = false;

    // driver frame
    private double driverZero = 0;

    // for the TeleOp after Auto: the Pinpoint's own pose, and where Auto left the robot
    private double rawX = 0, rawY = 0, rawH = 0;
    private FieldStart carried = null;
    private boolean armsDown = false;

    // pose history for the Limelight's delay
    private static final int HIST = 128;
    private final double[] hT = new double[HIST], hX = new double[HIST], hY = new double[HIST], hH = new double[HIST];
    private int hN = 0, hHead = 0;

    public Localizer(HardwareMap hw) {
        setUp = OdometryStore.load();
        pods = new PodDirections(OdometryStore.checked);

        pp = findPinpoint(hw);
        pinpointName = pp != null ? nameOf(hw, pp) : "";
        if (pp != null) setUpPinpoint();

        Limelight3A ll = hw.tryGet(Limelight3A.class, LIMELIGHT_NAME);
        if (ll != null) {
            try {
                ll.setPollRateHz(100);
                ll.start();
            } catch (RuntimeException e) {
                ll = null;
            }
        }
        limelight = ll;
        cameraRest = ll != null ? CameraRest.of(ll) : null;
        if (ll != null) CameraStore.load();
        if (ll != null) cameraRest.wake(() -> limelight.pipelineSwitch(LIMELIGHT_PIPELINE));     // no OpMode: it rested
    }

    /**
     * Before START, every loop, while the robot stands still: a Pinpoint that didn't answer at INIT is asked again about once a second. Never
     * more often: reading a silent device over and over hung the Control Hub (19 Dec 13:22 hub time).
     * @return it answered now
     */
    public boolean askAgain() { return pp != null && pinpoint == null && clock.seconds() - askedT >= 1 && setUpPinpoint(); }

    /** So many reads (10 ms apart) for where Auto ended, if they come back empty. */
    private static final int CARRIED_READS = 5;

    /** Asks the Pinpoint once; if it answers, (0, 0, 0) is where the robot stands now. */
    private boolean setUpPinpoint() {
        askedT = clock.seconds();
        if (!pinpointAnswers(pp)) return false;
        try {
            // It went on counting since Auto, and the reset below ends that: one read that came back empty must not lose it.
            for (int i = 0; i < CARRIED_READS; i++) {
                if (i > 0) Thread.sleep(10);
                pp.update();
                if (pp.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) continue;
                carried = CarriedPose.take(new double[]{
                        pp.getPosX(DistanceUnit.INCH), pp.getPosY(DistanceUnit.INCH), pp.getHeading(UnnormalizedAngleUnit.RADIANS)}, System.nanoTime());
                break;
            }
            configure(pp, ODO_FORWARD_SIGN, ODO_SIDEWAYS_SIGN, ODO_FORWARD_LEFT_MM, ODO_SIDEWAYS_AHEAD_MM);
            pp.resetPosAndIMU();          // robot still for ~0.25 s at init: the gyro calibrates
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();                 // STOP
            return false;
        } catch (RuntimeException e) {
            return false;
        }
        pinpoint = new PinpointReader(into -> ask(pp, into), clock::seconds);
        return true;
    }

    /** One read of the Pinpoint, in the reader's thread. */
    private static void ask(GoBildaPinpointDriver pp, PinpointReader.Reading into) {
        pp.update();
        GoBildaPinpointDriver.DeviceStatus status = pp.getDeviceStatus();
        into.status = status.toString();
        into.ready = status == GoBildaPinpointDriver.DeviceStatus.READY;
        into.x = pp.getPosX(DistanceUnit.INCH);
        into.y = pp.getPosY(DistanceUnit.INCH);
        into.h = pp.getHeading(UnnormalizedAngleUnit.RADIANS);
        into.w = pp.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);       // its gyro
        into.vx = pp.getVelX(DistanceUnit.INCH);                 // its own speeds: only logged
        into.vy = pp.getVelY(DistanceUnit.INCH);
        into.forward = pp.getEncoderX();                         // the pods' own counts
        into.sideways = pp.getEncoderY();
        // Nothing came back: the SDK hands out zeros then. They are not the position (0, 0) (22 Dec logs: the
        // position and the heading froze for 1-2 s after every one).
        into.ok = status != GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ && pp.getLoopTime() > 0;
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

    public static String nameOf(HardwareMap hw, HardwareDevice d) {
        Set<String> names = hw.getNamesOf(d);
        return names.isEmpty() ? "?" : names.iterator().next();
    }

    /** Pods: goBILDA 4-bar; X port = forward pod, Y port = sideways pod. Offsets in mm (left +, ahead +). */
    public static void configure(GoBildaPinpointDriver pp, double fwdSign, double sideSign, double leftMm, double aheadMm) {
        pp.setEncoderResolution(ODO_TICKS_PER_MM, DistanceUnit.MM);
        if (!Double.isNaN(ODO_YAW_SCALAR)) pp.setYawScalar(ODO_YAW_SCALAR);
        pp.setEncoderDirections(
                fwdSign >= 0 ? GoBildaPinpointDriver.EncoderDirection.FORWARD : GoBildaPinpointDriver.EncoderDirection.REVERSED,
                sideSign >= 0 ? GoBildaPinpointDriver.EncoderDirection.FORWARD : GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pp.setOffsets(leftMm, aheadMm, DistanceUnit.MM);
    }

    // ------------------------------------------------------------------ loop

    /** The drive's power since the last loop (forward, left) and the battery, before update(): which way the pods should count, and how far. */
    public void setDrivePower(double forward, double left, double batteryVolts) {
        powerForward = forward;
        powerLeft = left;
        volts = batteryVolts > 1 ? batteryVolts : NOMINAL_VOLTAGE;
    }

    /** The flower arms are down in front of the robot (they reach a wall before its front does). */
    public void setArmsDown(boolean down) { armsDown = down; }

    /** The driver says: the robot stands flat against a wall now (gamepad 2, left trigger and left stick held down). */
    public void sayAtWall() { sayWall = true; }
    /** ... and it was used this many times. */
    public int getWallsSaid() { return wallsSaid; }

    /** The driver's left stick moves the robot now (not a hold): only then the pods' directions are checked. */
    public void setDriven(boolean driven) {
        this.driven = driven;
        everDriven |= driven;
    }

    /** Call once per loop, after the bulk cache has been cleared. */
    public void update() {
        double now = clock.seconds();

        if (pinpoint != null) {
            PinpointReader.Reading r = pinpoint.get();
            if (r != null && r.number != ppNumber) {
                ppNumber = r.number;
                if (r.ok) useReading(r);
            }
            if (pinpoint.getMisses() >= PinpointReader.MISSES) ppReady = false;
            now = clock.seconds();                             // a reading may be newer than the start of this loop
            ppOk = ppReady && ppReadT >= 0 && now - ppReadT < 0.25;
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
        } else {                                                 // Pinpoint down: nothing moves
            omega = 0;
            vx = 0;
            vy = 0;
        }

        if (limelight != null) useCamera(now);
    }

    private void useReading(PinpointReader.Reading r) {
        double x = r.x, y = r.y, h = r.h, wp = r.w, now = r.t;   // now = when it was measured
        rawX = x; rawY = y; rawH = h;
        ppOwnVx = r.vx; ppOwnVy = r.vy;
        ppStatus = r.status;
        ppReady = r.ready;
        boolean gyroRate = ODO_GYRO_RATE && !Double.isNaN(wp);
        double dt = ppReadT >= 0 ? now - ppReadT : 0;
        pods.update(dt, x, y, h, powerForward, powerLeft, driven);
        count.update(dt, r.forward, r.sideways, x, y, h, wp, pods.getWayForward(), pods.getWayLeft());
        if (!count.isPositionPossible()) impossibleT = now;
        if (!count.isPositionPossible() && !count.isCaughtUp() && ppReadT >= 0) {     // it leapt: go on with what the pods counted
            leapX += count.getDx() - pods.getDx();
            leapY += count.getDy() - pods.getDy();
        }
        x = pods.getX() + leapX;
        y = pods.getY() + leapY;
        if (ppReadT >= 0) {
            boolean ok = count.isPositionPossible() || count.isCaughtUp();
            double dx = ok ? pods.getDx() : count.getDx(), dy = ok ? pods.getDy() : count.getDy(), before = blend.getPredicted();
            blend.update(dt, dx, dy, h, h - ppH, powerForward, powerLeft, volts, driven);
            useWalls(dt, x + blend.getAddX(), y + blend.getAddY(), h, blend.getPredicted() - before);
        }
        x += blend.getAddX() + (walls != null ? walls.getAddX() : 0);
        y += blend.getAddY() + (walls != null ? walls.getAddY() : 0);
        if (ppReadT >= 0) {
            if (dt > 1e-3 && dt < 0.2) {                         // speeds from what the pods counted
                ppVx = count.getDx() / dt;                       // (no filter: the counter hit brakes on it)
                ppVy = count.getDy() / dt;
                if (!gyroRate) ppW += 0.6 * ((h - ppH) / dt - ppW);
            }
        }
        if (gyroRate) ppW = wp;                                  // the gyro's own rate: no lag
        ppX = x; ppY = y; ppH = h;
        ppReadT = now;
    }

    private void useWalls(double dt, double x, double y, double h, double predicted) {
        if (walls == null) {
            if (!driven) {
                sayWall = false;                                 // not driven yet: INIT is the better guess, and not kept for later
                return;
            }
            FieldStart start = FieldView.getStart();             // set on the web page, else back on the wall, facing our hive
            walls = fix.isOnField() ? new FieldWalls(fix.getX(), fix.getY(), fix.getRot()) : start != null ? new FieldWalls(start.x, start.y, start.heading)
                    : new FieldWalls(SimShotDatabase.RED_INIT_X, SimShotDatabase.RED_INIT_Y, Math.PI);
        }
        walls.setFrontBusy(armsDown);
        if (fix.isOnField()) walls.setFrame(fix.getX(), fix.getY(), fix.getRot(), ppReadT - fixT < LL_WALLS_AFTER_S);
        double wasX = walls.getAddX(), wasY = walls.getAddY();
        if (walls.update(dt, x, y, h, blend.getStepX(), blend.getStepY(), predicted, blend.getDoubt(), powerForward, powerLeft,
                pods, blend.getStillS() >= 0.3, driven, sayWall)) wallsSaid++;
        sayWall = false;
        blend.corrected(walls.getAddX() - wasX, walls.getAddY() - wasY);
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

    /** The newest picture, if it shows a hive's tags. */
    private void useCamera(double now) {
        LLResult r;
        try {
            r = limelight.getLatestResult();
        } catch (RuntimeException e) {
            return;
        }
        if (!cameraRest.isFresh(r == null ? Double.NaN : r.getTimestamp(), now) || !r.isValid()) return;
        tags.clear();
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            if (!HiveTags.isHive(f.getFiducialId())) continue;
            Position p = f.getTargetPoseRobotSpace().getPosition().toUnit(DistanceUnit.INCH);     // x right, y down, z ahead
            tags.add(f.getFiducialId(), p.z, -p.x, -p.y);
        }
        tags.solve();
        if (tags.getSeen() > 0) pictures++;
        if (tags.getSeen() == 0 || !hasOdometry()) return;
        tagsT = now;
        if (Math.hypot(vx, vy) > LL_MAX_SPEED_IPS || Math.abs(omega) > LL_MAX_TURN_RADPS) return;
        double ageS = (r.getStaleness() + r.getCaptureLatency() + r.getTargetingLatency()) / 1000.0;
        int k = historyIndex(now - ageS);
        boolean atInit = !everDriven && Math.hypot(ox, oy) < 1 && Math.abs(heading) < Math.toRadians(3);
        boolean used = fix.picture(tags, hX[k], hY[k], hH[k], atInit);
        CameraStore.saveLearned();
        if (!used) return;
        fixT = now;
        if (fix.getOff() > 0.5) impossibleT = now;             // still moving to where the tags say: not something the hold may follow
        double h = hH[k] + fix.getRot(), p[] = tags.robotAt(h, 0);
        camera = new double[]{p[0], p[1], Math.toDegrees(wrap(tags.getHeading())), tags.getHeightOff(), tags.getUsed()};
    }

    /**
     * Where the robot stands at INIT (null: back on the wall, facing a hive); the hive's tags correct it. onlyNear: if they say something
     * else altogether, they are not used (Auto). Before START, every loop.
     */
    public void setStart(FieldStart start, boolean onlyNear) { fix.setStart(start, onlyNear); }

    /** Before START, every loop: this button held 0.5 s = "it stands flat with its back on the wall, the camera is wrong". */
    public void setWallButton(boolean held) {
        double now = clock.seconds();
        if (!held) wallButtonT = -1;
        else if (wallButtonT < 0) wallButtonT = now;
        else if (wallButtonT < 1e8 && now - wallButtonT >= 0.5) {
            wallButtonT = 1e9;                                   // once
            fix.setByWall();
        }
    }

    /** The camera moved the start enough to tell the driver ("" = it stands on its spot). */
    public String describeMovedStart() {
        double[] m = fix.getMoved();
        if (!fix.isOnField() || m[0] < 2 && Math.abs(m[1]) < 3) return "";
        return String.format(Locale.US, "The camera moved the start: %.1f in%s from the spot", m[0], Math.abs(m[1]) < 3 ? "" : String.format(Locale.US, ", %.0f deg", m[1]));
    }

    /** The hive the robot faces from its INIT spot at the wall, as the camera sees it: -1 red, +1 blue, 0 not known. */
    public int getFacing() { return fix.getFacing(); }
    /** The camera sees the robot somewhere else than its start spot: {x, y, heading}, or null. */
    public double[] getElsewhere() { return fix.getElsewhere(); }
    public boolean hasCamera() { return limelight != null; }
    /** Pictures with hive tags so far, and which cell of this hive is up in the newest one (HiveTags.getUp). For HiveTips. */
    public int getPictures() { return pictures; }
    public int getHiveUp(boolean blue) { return tags.getUp(blue); }

    /** The camera confirms where the robot is now: a sure picture just now, at the same place (LL_AGREE_*). */
    public boolean isCameraSure() { return limelight != null && confirms(fix, clock.seconds() - fixT); }

    static boolean confirms(FieldFix fix, double age) {
        return fix.isOnField() && !fix.isApart() && age <= LL_AGREE_S && fix.getOff() <= LL_AGREE_IN;
    }

    /** Why it doesn't, "" = it does. For people: isCameraSure() is quicker. */
    public String getCameraDoubt() {
        if (limelight == null) return "no camera \"" + LIMELIGHT_NAME + "\" in the configuration";
        return cameraDoubt(fix, clock.seconds() - fixT);
    }

    static String cameraDoubt(FieldFix fix, double age) {
        if (confirms(fix, age)) return "";
        String why = fix.getDoubt() == null ? "" : ": " + fix.getDoubt();
        if (!fix.isOnField()) return "it hasn't found the robot's place yet" + why;
        if (fix.isApart()) return String.format(Locale.US, "it sees the robot %.0f in from there", fix.getOff());
        if (age > LL_AGREE_S) return String.format(Locale.US, "not sure for %.0f s%s", age, why);
        return String.format(Locale.US, "it sees the robot %.1f in from there", fix.getOff());
    }

    /** For the log: {x, y, heading (deg) of the robot from the last picture alone, how much too high its tags look (in), how many (below 0: seen, but not sure), 1 = on the field}. */
    public double[] getCamera() {
        double now = clock.seconds();
        double seen = now - fixT < 0.1 ? camera[4] : now - tagsT < 0.1 && fix.getDoubt() != null ? -tags.getSeen() : 0;
        return new double[]{camera[0], camera[1], camera[2], camera[3], seen, fix.isOnField() ? 1 : 0};
    }

    // ------------------------------------------------------------------ from Auto to TeleOp

    /** Where the robot is on the field as counted from this INIT spot, or by the hive's tags: {x, y, heading}. */
    public double[] fromStart(FieldStart start) {
        if (fix.isOnField()) return getFieldPose();
        return new double[]{start.fieldX(ox, oy), start.fieldY(ox, oy), start.heading + heading};
    }

    /** Auto, every loop: keep where the robot is for the TeleOp after it. */
    public void keepForTeleOp(double[] fieldPose, boolean blue) {
        if (ppOk) CarriedPose.save(fieldPose, new double[]{rawX, rawY, rawH}, blue, System.nanoTime());
    }

    /** Where the robot stands now because Auto ended here, or null. */
    public FieldStart getCarried() { return setUp ? carried : null; }
    public boolean isCarriedBlue() { return CarriedPose.isBlue(); }

    // ------------------------------------------------------------------ commands

    /** Field-centric forward = this direction on the field (rad), for a robot that stood there at INIT. */
    public void setDriverForward(double fieldHeading, FieldStart start) { driverZero = fieldHeading - start.heading; }

    /** "Forward here": field-centric forward = the way the robot faces now. */
    public void resetDriverForward() { driverZero = heading; }

    // ------------------------------------------------------------------ state

    /**
     * Heading known: the Pinpoint's gyro, Pinpoint answering and READY. Needs no setup (the gyro
     * zeroes itself at INIT); field-centric and the heading hold use it. An upside-down Pinpoint
     * (heading backwards, normally caught by the setup) is caught by DriveAssist's guard.
     */
    public boolean hasHeading()   { return ppOk; }
    /** Position known: Pinpoint answering and READY, and the setup saved (directions checked). */
    public boolean hasOdometry()  { return pinpoint != null && setUp && ppOk; }
    /** Counted by the pods alone, in a frame of its own: {x, y, heading} now (in, rad). For the counter hit. */
    public double[] getPodPose() {
        double age = Math.min(clock.seconds() - ppReadT, 0.1), hc = count.getHeading() - ppH;   // carried on like the position
        double c = Math.cos(hc), s = Math.sin(hc);
        return new double[]{count.getX() + (ppVx * c - ppVy * s) * age, count.getY() + (ppVx * s + ppVy * c) * age,
                count.getHeading() + ppW * age};
    }

    /** The position on the field: {x, y, heading}, with the camera's fixes. */
    public double[] getFieldPose() { return new double[]{getX(), getY(), getHeading()}; }

    /** ... and it can be true: it didn't leap just now, the hive's tags don't move it now, and it is inside the field (no fix yet: within its length from the start). */
    public boolean isFieldPosePossible() {
        if (clock.seconds() - impossibleT < 0.3) return false;
        return fix.isOnField() ? Math.abs(getX()) <= 72 && Math.abs(getY()) <= 72 : Math.hypot(ox, oy) <= 204;
    }

    /** The pods count the way this power pushes (robot frame). */
    public boolean canSeeForward(double power) { return pods.canSeeForward(power); }
    public boolean canSeeLeft(double power)    { return pods.canSeeLeft(power); }
    public PodDirections getPods() { return pods; }

    /** Position AND heading known: the position hold needs this. */
    public boolean hasPose()      { return hasOdometry() && hasHeading(); }
    /** The counter hit may drive on the position: the pods count the way the motors drive (PodDirections). */
    public boolean isDirectionOk() { return pods.isDirectionOk(); }
    public boolean isOnField()    { return fix.isOnField(); }
    public boolean isSetUp()      { return setUp; }

    /** Odometry frame (smooth): x, y in inches, heading in radians (counter-clockwise +). */
    public double getOdomX()       { return ox; }
    public double getOdomY()       { return oy; }
    public double getOdomHeading() { return heading; }
    /** Field frame (once the hive's tags were seen; until then the odometry frame). */
    public double getX()       { return fix.toX(ox, oy); }
    public double getY()       { return fix.toY(ox, oy); }
    public double getHeading() { return wrap(heading + fix.getRot()); }
    /** Heading from the driver's "forward" (field-centric driving). */
    public double getDriverHeading() { return wrap(heading - driverZero); }
    /** Robot-frame speeds of the turning centre: forward and left in in/s, turn rate rad/s (CCW +). */
    public double getVx()    { return vx; }
    public double getVy()    { return vy; }
    public double getOmega() { return omega; }
    public double getSpeed() { return Math.hypot(vx, vy); }
    /** For the log: {gyro's turn rate (rad/s), speed counted by the pods x, y, the Pinpoint's own speed x, y (in/s, its frame)}. */
    public double[] getSpeeds() { return new double[]{ppW, ppVx, ppVy, ppOwnVx, ppOwnVy}; }

    /** For the log: {x, y the prediction added, x, y the walls added} (in, odometry frame). */
    public double[] getFixes() {
        return new double[]{blend.getAddX(), blend.getAddY(), walls != null ? walls.getAddX() : 0, walls != null ? walls.getAddY() : 0};
    }

    public String describe() {
        String odo;
        if (pp != null && pinpoint == null)
            odo = "NO POSITION: Pinpoint '" + pinpointName + "' (" + pp.getConnectionInfo() + ") does NOT ANSWER - check its plug and that the configuration has the hub and I2C bus it is plugged into";
        else if (pinpoint == null)
            odo = "NO POSITION: no goBILDA Pinpoint in the configuration (pods can't be read from an I2C port without one)";
        else if (!setUp)
            odo = "Pinpoint '" + pinpointName + "': heading OK - NO POSITION / counter hit until '33541 Odometry Setup' is run";
        else
            odo = "Pinpoint '" + pinpointName + "' (pods + gyro" + (OdometryStore.checked ? ")"
                    : "; old or rough setup: drive forward and sideways a moment, then the counter hit works)");
        String ll = limelight != null ? " | Limelight on" : " | no Limelight";
        return odo + ll;
    }

    /** What the camera sees and says, for the Driver Station. */
    public String describeCamera() {
        if (limelight == null) return "none";
        boolean now = clock.seconds() - tagsT < 0.5;
        String sees = now ? tags.getSeen() + " tags" + (tags.getUsed() < tags.getSeen() ? " (" + tags.getUsed() + " count)" : "") + ": " + tags.describe() : "no hive tags";
        if (now && fix.getDoubt() != null) sees = "NOT SURE, so not used: " + fix.getDoubt() + " | " + sees;
        return sees + " | " + fix.describe() + cameraRest.describe() + (Math.abs(tags.getHeightOff()) > 1.5 && tags.getUsed() > 0
                ? String.format(Locale.US, " | !! the tags look %+.1f in too high: check LL Pitch and LL Up", tags.getHeightOff()) : "");
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Pose", hasOdometry()
                ? String.format(Locale.US, "x %.1f  y %.1f in  heading %.1f deg  %s", getX(), getY(),
                        Math.toDegrees(getHeading()), fix.isOnField() ? "(FIELD)" : "(from start)")
                : String.format(Locale.US, "heading %.1f deg (no position)", Math.toDegrees(getHeading())));
        if (hasOdometry() && !pods.describe().isEmpty()) t.addData("Pods", pods.describe());
        if (hasOdometry() && blend.getPredicted() > 0.5) t.addData("Predicted", "%.0f in the pods didn't count%s", blend.getPredicted(),
                blend.blindWays().isEmpty() ? "" : " | a pod counts nothing going" + blend.blindWays());
        if (walls != null && !walls.describe().isEmpty()) t.addData("Walls", walls.describe());
        if (pinpoint != null && !ppReady) t.addData("Pinpoint", "%s%s", ppStatus,
                setUp ? "" : " (setup not run)");
        if (limelight != null) t.addData("Camera", describeCamera());
        if (pinpoint != null && pinpoint.getAllMisses() > 0) t.addData("Pinpoint", "%d failed reads", pinpoint.getAllMisses());
    }

    /**
     * Hand this loop's pose to the live field views (FieldView: the web page at home, the Driver
     * Station map). Call once per loop after update(); costs a few microseconds.
     */
    public void publishView(String state) {
        FieldView.publish(hasOdometry(), hasHeading(), setUp, fix.isOnField(), getX(), getY(), getHeading(),
                getSpeed(), omega, state);
    }

    /** An odometry-frame heading in the field frame (what getHeading uses). */
    public double toFieldHeading(double odomHeading) { return wrap(odomHeading + fix.getRot()); }

    public static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    public void stop() {
        if (pinpoint != null) pinpoint.stop();
        if (limelight != null) {
            try { limelight.stop(); } catch (RuntimeException ignored) { }
        }
    }
}
