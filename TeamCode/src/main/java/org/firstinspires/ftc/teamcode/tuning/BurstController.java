package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.control.FeedMotor;
import org.firstinspires.ftc.teamcode.control.FlywheelModel;
import org.firstinspires.ftc.teamcode.subsystems.DistanceSpeed;
import org.firstinspires.ftc.teamcode.subsystems.DrivingSpeed;
import org.firstinspires.ftc.teamcode.subsystems.SimShotDatabase;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.Locale;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.TimeoutException;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * One burst of 4 pollen, and the gamepad 2 reports that teach it.
 *
 * PER-POLLEN SPEED CONTROL (RobotConstants.BURST_PER_POLLEN, default since 19 Dec 2026): every
 * pollen has its own aim (scoring window per pollen + its trim, gamepad 2 dpad up / down). Pollen 1
 * waits at its aim before the supply starts; after each hit the supply holds the next pollen
 * (holdSupply) until the flywheel model says the flywheel will be at that pollen's aim as it
 * touches the roller, then runs until its hit. No stop when the flywheel is already there. Each
 * pollen's aim, speed, wait and IN / LOW / HIGH count show on the Driver Station and go to the
 * pollen log (PollenLog). With BURST_PER_POLLEN off, the 18 Dec burst below:
 *
 * The supply never stops and never slows during a burst (18 Dec 2026, team decision): once it
 * starts it runs at full power until the trigger is released. The only free choice is how fast
 * pollen 1 leaves (the START SPEED); pollen 2-4 follow ~65-90 ms apart, each leaving slower than
 * the one before.
 *   spin-up       the flywheel goes to the start speed (full power, then held); startReady() lets
 *                 the supply start once it holds it (or has stopped climbing, or after
 *                 BURST_READY_MAX_S). Without MODEL_CONTROL: after the fixed BURST_SPINUP_DELAY.
 *   pollen 1      held at the start speed
 *   pollen 2-4    with a scoring window: FULL power (the plan already counts on each one leaving
 *                 slower). No window yet: the power that brings the flywheel back to the target
 *                 BURST_GAP_S after the last pollen. Never above the start speed, so a late
 *                 pollen doesn't leave faster than pollen 1.
 *   start speed   the scoring window's plan (ShotWindow.plan: the most pollen expected IN), or
 *                 target + BURST_START_BOOST_RPM while this preset has no IN reported yet; at most
 *                 BURST_START_HEADROOM_RPM below full power on this battery; lowered on a high
 *                 battery (startBatteryTrim).
 * Hits and each pollen's speed come from the PollenDetector.
 *
 * diff between dec 17 early controller and dec 18 late controller:
 * 1. the structural change, the strucutre added a gecko wheel list after the wheel which allow supply to birng more up to shooter.
 *
 *
 * DISTANCE (SHOT_SPEED_BY_DISTANCE, 22 Dec 2026): setSpot() says where the robot stands. Every
 * pollen's aim is then the wall's aim + DistanceSpeed.rpm (0 at the wall, where the window was
 * learned). While the robot drives, the pollen still to come follow it (followSpot). No spot, the Y speed, or no window yet:
 * the wall's aims.
 *
 * GAMEPAD 2 LEFT TRIGGER + DPAD UP / DOWN: the target's change from the A / Y speed goes onto every pollen's aim.
 *
 * AUTO ADJUST (AutoAdjust, 23 Dec 2026): how much speed a pollen takes, how hard the flywheel's motor pushes and how much
 * longer a pollen must wait that leaves too slow are measured in every burst and used at once.
 *
 * LEARNING where the pollen land: only a gamepad 2 report (applyReport) does that: the reported pollen go into
 * the scoring window (edges + burst shape), which plans the next start speed. A burst on its own
 * never changes the window. A burst shot away from the wall teaches the place it was shot from (DistanceSpeed), and the window
 * too when that is close to the wall (it counts less there: DistanceSpeed.wallShare). One from an unknown place teaches nothing
 * (Y: its own window). The fit and the files are done beside the drive loop (WORKER), which takes the new window when it is
 * ready. A second report of the same burst replaces the first; undoReport (gamepad 2 SHARE) goes back to how everything was
 * before the last reported burst, and before the one before that with the next press (STEPS_BACK).
 * ONLY FULL BURSTS (team, 23 Dec 2026): with fewer than 4 pollen counted or reported nothing is learned from the report, and
 * AutoAdjust goes back to what it was before that burst. Which pollen had which speed isn't sure then, and 3 are not shot
 * like 4.
 */
public class BurstController {

    private static final int N = 4;

    /** PC simulation only: its own time source (null on the robot = the real clock). */
    public static DoubleSupplier simClock = null;
    private final ElapsedTime clock = new ElapsedTime();
    private double now() { return simClock != null ? simClock.getAsDouble() : clock.seconds(); }

    private final PollenDetector detector = new PollenDetector();
    private final AutoAdjust adjust = AutoAdjust.shared();
    private boolean learnTook = false;
    /** What the loop plans from: only read. The reports go into the learner, and a fitted copy of that takes its place. */
    private ShotWindow window = new ShotWindow();
    private ShotWindow learner;                              // only WORKER's, like the two below
    /** One thread for all OpModes: learns, fits and saves in the order of the reports. */
    private static final ExecutorService WORKER = Executors.newSingleThreadExecutor(r -> {
        Thread t = new Thread(r, "33541 reports");
        t.setDaemon(true);
        return t;
    });
    private final AtomicReference<Learned> learned = new AtomicReference<>();
    /** Reports and undos given to the learner, and how many of them are in the window. */
    private int asked = 0, taken = 0;
    /** What to say once the newest report is in the window (null: nothing). */
    private Supplier<String> tell = null;
    private static final class Learned {
        final int number;
        final String tag, error;
        final ShotWindow window;
        final DistanceSpeed places;
        final DrivingSpeed driving;
        Learned(int number, String tag, ShotWindow window, DistanceSpeed places, DrivingSpeed driving, String error) {
            this.number = number; this.tag = tag; this.window = window; this.places = places; this.driving = driving; this.error = error;
        }
    }
    private ShotWindow.Plan plan = null;
    private String planTag = "A";
    /**
     * A or Y: the shooter button that picked the speed (gamepad 2 left trigger + A / Y) = the scoring window the
     * bursts plan from and the reports teach. Kept through dpad +/- changes. null = from the
     * target (Y only at exactly SHOOTER_FAR_RPM), as in Auto and the Shooter Test.
     */
    private String preset = null;
    /** The window the last burst was planned from: its report teaches that window. */
    private String lastTag = null;
    private static final double PLAN_AGAIN_RPM = 30;
    private double planT = -10, planTop = 0, topRpm = 0, tau = 0.36, liveTarget = 0;
    /** The supply's start before each touch: how long it takes (s), and how much lower the flywheel's top speed is meanwhile (rpm). */
    private double feedS = 0.11, feedLoss = 250;
    /** Pollen 1's best speed at the wall if the battery had no limit (NaN: no window). */
    private double freeStart = Double.NaN;

    // ---- speed by distance: where the robot stands (NaN: unknown), and where the last burst was shot
    private final DistanceSpeed distance = new DistanceSpeed();
    private DistanceSpeed placeLearner;
    /** The same for bursts shot while driving: their reports teach only this, and no other report does. */
    private final DrivingSpeed driving = new DrivingSpeed();
    private DrivingSpeed drivingLearner;
    /** How fast it drives now, at the hive and to the left of it (in/s, DrivingShot), and where every pollen left {range, bearing, to, left}. */
    private double drivesTo = 0, drivesLeft = 0;
    private final double[][] leftAt = new double[N][];
    private double[][] lastLeftAt = new double[N][];
    /** From this many pollen shot while driving on it is a burst shot while driving. */
    private static final int DROVE_FROM = 2;
    /** All learners before each learned report, the newest last. */
    private final ArrayDeque<Object[]> before = new ArrayDeque<>();
    private double range = Double.NaN, bearing = Double.NaN;
    private double burstRange = Double.NaN, burstBearing = Double.NaN, burstDistanceRpm = 0, burstPlaceRpm = 0;
    /** The distance's part in the aims now; the robot drove on before the last pollen left. */
    private double aimedRpm = 0;
    private boolean burstMoved = false, lastMoved = false;
    private static final double SAME_SPOT_IN = 4;
    private double lastRange = Double.NaN, lastBearing = Double.NaN, lastPlaceRpm = 0;
    /** What the full battery took off the aims (startBatteryTrim) of this burst, and of the last finished one. */
    private double burstTrim = 0, lastTrim = 0;
    private boolean aKnown = false;

    // ---- battery (start-speed trim) and the flywheel now
    private double startVolts = 0, rpmNow = 0;

    // ---- the burst in progress
    private boolean burstActive = false, wasFeeding = false;
    private double feedStart, lastHit = -100, lastFeedTime = -100;
    /** The supply stood before this burst; within AGAIN_S of the last time it ran it is the same try. */
    private boolean fromRest = true;
    private static final double AGAIN_S = 0.5;
    private int hits = 0, liveBurstNo = 0;
    private final double[] exits = nan(), gapMs = nan(), aims = nan();
    private double lastExitRpm = Double.NaN, lastHitGapMs = Double.NaN, currentAim = Double.NaN;
    /** This burst's start speed (pollen 1, and the most any later pollen may leave at). */
    private double startAim = Double.NaN;
    /** The flywheel waits this fast for it: the supply and the intake start just before pollen 1, and the battery sags. */
    private double startHold = Double.NaN, startFeedS = 0.11, startFeedLoss = 250;

    // ---- spin-up readiness
    private double readySince = -1, steadySince = -1, steadyRpm = 0;
    /** Last power planned was full power (climbing to the start speed). */
    private boolean fullPower = false;
    /** Last time the flywheel stopped climbing below its aim at full power, and by how much. */
    private double stuckT = -100, stuckShortRpm = 0;
    private static final double STEADY_S = 0.15, STEADY_TOL_RPM = 150, STUCK_S = 0.25;

    // ---- burst time: trigger -> the last pollen's hit (seen), for the driver
    private boolean wasHeld = false;
    private double triggerT = Double.NaN, lastBurstS = Double.NaN;
    private int lastBurstHits = 0;

    // ---- the last finished burst (what a report is about)
    private int bursts = 0, shot = 0, learnedBurst = -1, scoredBurst = -1, learnedReports = 0;
    private double[] lastExits = nan(), lastGapMs = nan();
    private double lastTarget = 0;
    /** How many pollen it counted. */
    private int lastCounted = 0;
    /** What a pollen takes and its waits, before this burst and before the last finished one (AutoAdjust.state). */
    private double[] adjustBefore = adjust.state(), lastAdjustBefore = adjustBefore;

    // ---- undo (gamepad 2 SHARE): every learned report of this run, the newest last
    private static final class Step {
        final int burst;
        final String tag;
        final int[] codes;
        final double[] adjust;
        Step(int burst, String tag, int[] codes, double[] adjust) {
            this.burst = burst; this.tag = tag; this.codes = codes; this.adjust = adjust;
        }
    }
    private final ArrayDeque<Step> steps = new ArrayDeque<>();
    private static final int STEPS_BACK = 20;

    // ---- per-pollen control (BURST_PER_POLLEN): the supply may bring the next pollen
    private boolean released = true;
    private double holdSince = Double.NaN;
    /** The pollen on its way was let go because the flywheel would be at its aim. */
    private boolean rightSpeed = false;
    /** ms the supply held each pollen before letting it go (pollen 1: NaN, it waits at the start). */
    private final double[] waitMs = nan();
    /** Supply let pollen k go at releaseT[k]; its hit was seen leadMs[k] later (its travel + POLLEN_SEEN_S). */
    private final double[] releaseT = nan(), leadMs = nan();
    private double[] lastLeadMs = nan();
    /** Supply stopped early on a likely touch at earlyStopT (NaN: not now, POLLEN_EARLY_STOP). */
    private double earlyStopT = Double.NaN;
    /** ms the supply stopped before each pollen's hit was sure (NaN: no early stop for it). */
    private final double[] earlyMs = nan();
    private double[] lastEarlyMs = nan();
    private double sumEarlyMs = 0;
    private int nEarly = 0, earlyFalse = 0, earlyChances = 0;
    // How far the supply has moved the line of pollen: now, over the last third of a second, and up to the last pollen's touch.
    private final FeedMotor line = new FeedMotor();
    private final ArrayDeque<double[]> movedBefore = new ArrayDeque<>();
    private double movedAtTouch = 0, movedAtFalse = Double.NEGATIVE_INFINITY, ranS = 0, ranT = Double.NaN;
    private boolean supplyRuns = false;
    /** This early stop is a stop ahead (POLLEN_STOP_MARGIN_S), not a likely touch. */
    private boolean aheadStop = false;
    /** Stops ahead for the pollen on its way so far, and how far the line must have moved for the next one. */
    private int looks = 0;
    private double lookAt = 0;
    /** The highest speed at which each pollen of this burst scores as well as at its aim. */
    private final double[] most = nan();
    private double sumLeadMs = 0;
    private int nLead = 0;
    private double[] lastWaitMs = nan(), lastAims = nan();
    /** This run's reports per pollen: IN / LOW / HIGH counts (the per-pollen counter). */
    private final int[] inN = new int[N], lowN = new int[N], highN = new int[N];
    private int[] countedCodes = null;
    private PollenLog pollenLog = null;

    // ---- score + status
    private int lastIn = -1, lastReported = 0, perfectStreak = 0, bestStreak = 0;
    private String lastAction = "Hold right trigger: a burst";
    /** IN per burst the battery costs now (full power can't reach the best start speed). */
    private double batteryCostIn = 0;
    /** Warn the driver from this much. */
    private static final double BATTERY_WARN_IN = 0.15;

    public BurstController() {
        if (simClock == null) {
            try {
                WORKER.submit(() -> { }).get(2, TimeUnit.SECONDS);   // the last OpMode's reports are saved first
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            } catch (ExecutionException | TimeoutException ignored) {
                // read what is there
            }
        }
        window.load();
        window.prepare("A");
        learner = window.copy();
        distance.load();
        distance.fit(window);
        placeLearner = distance.copy();
        driving.load();
        driving.fit(window, distance);
        drivingLearner = driving.copy();
        windowChanged("A");
    }

    /** This window was loaded or taught: is there one for A, and pollen 1's best speed from it. */
    private void windowChanged(String tag) {
        aKnown = window.known("A");
        if (tag.equals("A")) {
            freeStart = aKnown ? planFor("A", SHOOTER_MAX_RPM, SHOOTER_MAX_RPM).start : Double.NaN;
            fullStart = aKnown ? window.planPerPollen("A", SHOOTER_MAX_RPM, SHOOTER_MAX_RPM, SHOOTER_MAX_RPM, tau, SHOOTER_MAX_RPM, 0, 0, BURST_GIVE_UP_WEAK, null).start
                    : Double.NaN;
        }
        planT = -10;                                         // re-plan now
    }

    /** Beside the drive loop; in the PC simulation, with its own time, at once. */
    private static void inBackground(Runnable r) {
        if (simClock != null) r.run();
        else WORKER.execute(r);
    }

    /** The learners take this change, save it and work out a new window and places, which the loop then takes (takeLearned). */
    private void teach(String tag, Runnable change) {
        final int number = ++asked;
        inBackground(() -> {
            try {
                change.run();
                learner.save();
                placeLearner.save();
                drivingLearner.save();
                learner.prepare(tag);
                if (tag.equals("A")) {                       // the places go with the window, driving with both
                    placeLearner.fit(learner);
                    drivingLearner.fit(learner, placeLearner);
                }
                learned.set(new Learned(number, tag, learner.copy(), placeLearner.copy(), drivingLearner.copy(), null));
            } catch (RuntimeException e) {                   // out of a thread of its own it would close the robot app
                learned.set(new Learned(number, tag, null, null, null, e.toString()));
            }
        });
        if (simClock != null) takeLearned();
    }

    /** Every loop outside a burst: is a new window ready? */
    private void takeLearned() {
        Learned l = learned.getAndSet(null);
        if (l == null) return;
        taken = l.number;
        if (l.window != null) {
            window = l.window;
            distance.take(l.places);
            driving.take(l.driving);
            windowChanged(l.tag);
        }
        if (isLearning()) return;                            // a newer report is still on its way
        if (l.error != null) lastAction = "!! Report NOT learned: " + l.error;
        else if (tell != null) lastAction = tell.get();
        tell = null;
    }

    /** A report is still being learned (a moment, beside the drive loop). */
    public boolean isLearning() { return taken < asked; }

    /**
     * Where the robot stands: inches from its centre to the cell's opening, and degrees off the way
     * the opening faces (NaN, NaN: unknown). Call every loop before update().
     */
    public void setSpot(double range, double bearing) { setSpot(range, bearing, 0); }

    /** The same while the robot drives: driveRpm more than standing there (DrivingShot). */
    public void setSpot(double range, double bearing, double driveRpm) {
        this.range = range;
        this.bearing = bearing;
        this.driveRpm = driveRpm;
        drivesTo = drivesLeft = 0;
    }

    /** All of it as ShotLight.spot says: {range, bearing, driveRpm, speed at the hive, speed to the left of it}; null: no position. */
    public void setSpot(double[] spot) {
        if (spot == null) {
            setSpot(Double.NaN, Double.NaN, 0);
            return;
        }
        setSpot(spot[0], spot[1], spot[2]);
        drivesTo = spot[3];
        drivesLeft = spot[4];
    }

    /** Shooting while driving (WalkingShot), every loop before update(): it is on, and the next pollen must wait for the aim. */
    public void setWalking(boolean walking, boolean waits) {
        this.walking = walking;
        walkWaits = walking && waits;
    }
    private boolean walking = false, walkWaits = false;
    private double driveRpm = 0;

    /** The aims follow the distance now. */
    public boolean followsDistance() {
        return SHOT_SPEED_BY_DISTANCE && perPollen() && aKnown && tagFor(liveTarget).equals("A")
                && !Double.isNaN(range + bearing);
    }

    /** Rpm added to every pollen's aim for the distance (0: at the wall, or not following it). */
    public double getDistanceRpm() {
        return followsDistance() ? distance.rpm(range, bearing) + driveRpm + driving.rpm(range, drivesTo, drivesLeft) : 0;
    }

    /** Gamepad 2 left trigger + dpad up / down: how much the driver moved the target from the A / Y speed (rpm). */
    private double driverRpm(double target) {
        return target <= 0 ? 0 : target - (tagFor(target).equals("Y") ? SHOOTER_FAR_RPM : SHOOTER_NEAR_RPM);
    }

    /**
     * How far pollen 1's best speed here is above what the flywheel reaches on this battery (rpm, 0: it does). For the light and the Driver
     * Station; the shooting itself goes by the battery of the moment.
     */
    public double getShortRpm() { return shortRpm(driverRpm(liveTarget) + getDistanceRpm()); }

    /** Not even a burst at the wall gets its speed from this battery: charge it (the light then flashes red / orange). */
    public boolean isBatteryLow() {
        return perPollen() && tagFor(liveTarget).equals("A") && shortRpm(0) > SHOT_LIGHT_SHORT_RPM;
    }

    /** @param more rpm on top of the wall's speed */
    private double shortRpm(double more) {
        double top = Math.max(bestTop, bestTopBefore);
        if (top <= 0 || Double.isNaN(fullStart)) return 0;
        return Math.max(0, fullStart + more + POLLEN_TRIM_RPM[0] - startBatteryTrim()
                - Math.min(top - BURST_START_HEADROOM_RPM, SHOOTER_MAX_RPM));
    }

    /** Pollen 1's best speed at the wall with a full battery. (freeStart goes down with the battery: the flywheel's limit is in it.) */
    private double fullStart = Double.NaN;
    /** The flywheel's top speed without jumps, its best since bestTopFrom and in the SHOT_LIGHT_DIP_S before that. */
    private double calmTop = 0, calmT = Double.NaN, bestTop = 0, bestTopBefore = 0, bestTopFrom = Double.NEGATIVE_INFINITY;

    /** Every loop, shooter on or off: what this battery gives between the dips and the pushes of the motors. */
    private void rememberTop(double now, FlywheelModel model, double voltage) {
        if (voltage < 7) return;                             // not a reading
        double top = model.steadyRpm(1.0, voltage), dt = now - calmT;
        calmT = now;
        calmTop = dt >= 0 && dt < 1 ? calmTop + (top - calmTop) * (1 - Math.exp(-dt / SHOT_LIGHT_SMOOTH_S)) : top;
        if (now - bestTopFrom >= SHOT_LIGHT_DIP_S) {
            bestTopBefore = now - bestTopFrom < 2 * SHOT_LIGHT_DIP_S ? bestTop : 0;
            bestTop = 0;
            bestTopFrom = now;
        }
        bestTop = Math.max(bestTop, calmTop);
    }

    /** Per-pollen speed control on (RobotConstants.BURST_PER_POLLEN, needs MODEL_CONTROL). */
    public static boolean perPollen() {
        return MODEL_CONTROL && BURST_PER_POLLEN && BALLS_PER_BURST == N;
    }

    /** Writes one row per pollen per burst, and the reports (null = none). */
    public void setPollenLog(PollenLog log) { pollenLog = log; }

    /**
     * Per-pollen control: true while the supply must hold the next pollen (the flywheel is not
     * at its aim yet), or the pollen being shot likely touches the roller (POLLEN_EARLY_STOP). FeedControl
     * checks it before setting the supply and again right after update().
     */
    public boolean holdSupply() {
        return perPollen() && burstActive
                && ((!released && hits >= 1 && hits < N) || !Double.isNaN(earlyStopT) || walkWaits && hits < N);
    }

    /** Gamepad 2 dpad up / down: pollen k's trim (saved). Not while a burst is live. */
    public void adjustTrim(int k, double delta) {
        if (k < 0 || k >= N || burstActive) return;
        POLLEN_TRIM_RPM[k] = Range.clip(POLLEN_TRIM_RPM[k] + delta, -1500, 1500);
        ShooterGainStore.save();
        planT = -10;                                         // re-plan now
        lastAction = String.format(Locale.US, "Pollen %d trim %+.0f rpm (saved)", k + 1, POLLEN_TRIM_RPM[k]);
    }

    // ================================================================ spin-up

    /**
     * Spin-up: may the supply start, this long after the trigger was pressed? With MODEL_CONTROL:
     * once the flywheel has held the start speed (within BURST_READY_TOL_RPM) for
     * BURST_READY_SETTLE_S, or has stayed steady (one speed step) for STEADY_S within
     * STEADY_TOL_RPM of it (a flywheel model that is a bit off holds a little beside the aim), or
     * has stopped climbing at full power for STUCK_S (it can't get there: roller rubbing, weak
     * battery - waiting won't help), at the latest after BURST_READY_MAX_S. Otherwise after the
     * fixed BURST_SPINUP_DELAY.
     */
    /** Shooter on, trigger not held, flywheel holding pollen 1's start speed: a burst starts at once. */
    public boolean isStartReady() {
        return MODEL_CONTROL && SHOOTER_WAIT_AT_START && readySince >= 0 && now() - readySince >= BURST_READY_SETTLE_S;
    }

    /** Driver's shooter line while waiting at the start speed ("" when not waiting there). */
    public String startWaitInfo(boolean shooterOn, boolean held) {
        if (!shooterOn || held || !MODEL_CONTROL || !SHOOTER_WAIT_AT_START || Double.isNaN(currentAim)) return "";
        return String.format(Locale.US, "%s at start speed %.0f (A/Y %.0f)",
                isStartReady() ? "READY" : "going to", currentAim, liveTarget);
    }

    /**
     * The same, for the shooter's target now: false while the target differs from the one the last
     * update() measured readiness for (A / Y / dpad this loop), so a stale "ready" can't start it.
     */
    public boolean startReady(double sinceTrigger, double target) {
        return target == liveTarget && startReady(sinceTrigger);
    }

    public boolean startReady(double sinceTrigger) {
        if (!MODEL_CONTROL || BALLS_PER_BURST != N) return sinceTrigger >= BURST_SPINUP_DELAY;
        double now = now(), steady = steadySince >= 0 ? now - steadySince : 0;
        return sinceTrigger >= BURST_READY_MAX_S
                || (readySince >= 0 && now - readySince >= BURST_READY_SETTLE_S)
                || startsInside
                || (steady >= STEADY_S && Math.abs(rpmNow - currentAim) <= STEADY_TOL_RPM)
                || stuckBelow(currentAim);
    }

    /**
     * True when the flywheel has stopped climbing at full power below `aim` (STUCK_S without
     * moving one speed step): it can't get there now (roller rubbing, weak battery, flywheel
     * model out of date), so waiting longer won't help. Remembered for the driver's warning.
     */
    private boolean stuckBelow(double aim) {
        double now = now();
        if (!fullPower || steadySince < 0 || now - steadySince < STUCK_S || Double.isNaN(aim) || rpmNow >= aim - 15) return false;
        stuckT = now;
        stuckShortRpm = aim - rpmNow;
        return true;
    }

    /** Spin-up line for the driver: what the supply is waiting for. */
    public String spinUpStatus(double sinceTrigger) {
        if (!MODEL_CONTROL) return String.format(Locale.US, "spin-up wait %.1f s", Math.max(0, BURST_SPINUP_DELAY - sinceTrigger));
        return String.format(Locale.US, "spin-up: %.0f -> start %.0f rpm%s", rpmNow, currentAim,
                readySince >= 0 ? " (holding)" : "");
    }

    /** Last burst: trigger -> the last pollen seen (~0.05 s after it touched the flywheel), s. NaN: none seen. */
    public double getLastBurstS() { return lastBurstS; }

    /** Last burst's time for the driver: "0.36 s to pollen 4" (trigger -> the last pollen seen). */
    public String getLastBurstInfo() {
        return Double.isNaN(lastBurstS) ? "-" : String.format(Locale.US, "%.2f s to pollen %d", lastBurstS, lastBurstHits);
    }

    /** Start speed trim for a high battery: -BATTERY_START_RPM_PER_V per volt above the reference. */
    public double startBatteryTrim() {
        if (BATTERY_START_RPM_PER_V <= 0 || startVolts <= 0) return 0;
        return Math.max(0, startVolts - BATTERY_START_REF_V) * BATTERY_START_RPM_PER_V;
    }

    /** What the battery gives while the flywheel holds its speed: the flywheel's own push is taken out, the drive's sag counts slowly. */
    private void rememberVolts(double now, double rpm, double power, double voltage) {
        double dt = Range.clip(now - voltsT, 0, 0.3);
        voltsT = now;
        if (voltage < 7) return;                             // not a reading
        double calm = voltage + BATTERY_OHMS * Math.max(0, Shooter.batteryAmps(power, rpm, voltage)) - SHOT_LIGHT_HOLD_V;
        startVolts = startVolts <= 0 ? calm : startVolts + (calm - startVolts) * (1 - Math.exp(-dt / (calm < startVolts ? BATTERY_SAG_S : BATTERY_BACK_S)));
    }
    private double voltsT = 0;

    // ================================================================ per loop

    /** Call once per loop after the shooter target and the supply are set. */
    public void update(Shooter shooter, boolean feeding, boolean held) {
        shooter.setPlannedPower(update(now(), shooter.isEnabled(), shooter.getTargetRpm(),
                shooter.getCurrentRpm(), shooter.getPower(), shooter.getVoltage(),
                shooter.model, feeding, held));
    }

    /**
     * Hardware-free version (also used by the PC simulation).
     * @return power to apply this loop, or NaN for normal speed control.
     */
    public double update(double now, boolean shooterOn, double target, double rpm, double power,
                         double voltage, FlywheelModel model, boolean feeding, boolean held) {
        if (!burstActive) takeLearned();
        line.update(now, supplyRuns ? 1 : 0, voltage);
        if (supplyRuns && now - ranT < 0.2) ranS += now - ranT;
        ranT = now;
        movedBefore.addLast(new double[]{now, line.getMoved()});
        while (movedBefore.size() > 2 && movedBefore.peekFirst()[0] < now - 0.35) movedBefore.pollFirst();
        double u = plan(now, shooterOn, target, rpm, power, voltage, model, feeding, held);
        supplyRuns = feeding && !holdSupply();
        line.update(now, supplyRuns ? 1 : 0, voltage);
        return u;
    }

    /** How far the line had moved at that time. */
    private double movedAt(double t) {
        double[] a = movedBefore.peekFirst();
        for (double[] b : movedBefore) {
            if (b[0] >= t) return b[0] <= a[0] ? b[1] : a[1] + (t - a[0]) / (b[0] - a[0]) * (b[1] - a[1]);
            a = b;
        }
        return a[1];
    }

    /** How far the line has moved since the last pollen touched (pollen 1: since the supply's start). */
    private double movedOn() { return line.getMoved() - movedAtTouch; }

    /**
     * The flywheel's speed when the held pollen touches it, if the supply starts now. Its start pulls the battery down, and
     * the intake's push more: the supply gets going slower and the flywheel gains next to nothing on the way.
     */
    private double speedOnArrival(double now, double rpm, double voltage, FlywheelModel model, int k) {
        double from = rpm, up = k == 0 ? startRpm(liveTarget) + startSag() : goal(k);
        if (k > 0 && now - lastHit < POLLEN_DROP_S && !Double.isNaN(exits[k - 1])) {
            // The reading still falls: count from the speed before the hit, less what a pollen takes.
            double since = Math.max(0, now - (lastHit - POLLEN_SEEN_S) - POLLEN_CONTACT_S);
            from = model.predict(exits[k - 1] - adjust.getTakes(), 1, since, voltage);
        } else if (!SHOOTER_SEE_NOW && rpm < up - 15) from = Math.min(up, model.predict(rpm, 1, SHOT_SENSOR_LAG, voltage));
        return line.arrive(Math.max(0.01, POLLEN_TRAVEL_S[k] - (k == 0 ? 0 : movedOn())), model, from, up, voltage,
                k == 0 || ranS < INTAKE_PUSH_S ? INTAKE_PUSH_POWER : 0)[1] - (k == 0 ? 0 : adjust.getExtra(k));
    }

    /** Too fast on arrival? What the flywheel gains while it still climbs (AutoAdjust, extra below 0) it doesn't gain when it holds its speed. */
    private double whenHolding(double at, int k) { return at + Math.min(0, adjust.getExtra(k)); }

    /** The flywheel goes this far for pollen k: what scores as well, and as far as its supply waits for (AutoAdjust, "extra"). */
    private double goal(int k) { return Math.max(most[k], aims[k] + adjust.getExtra(k)); }

    /**
     * The flywheel's speed without the reading's jitter (SHOOTER_SMOOTH_S). Not while a pollen pulls it down, and not until the
     * reading shows all of that: then the reading itself counts.
     */
    private double smooth(double now, double read, FlywheelModel model) {
        double dt = now - smoothT, was = smoothRpm;
        smoothT = now;
        boolean pulled = detector.isInContact() || now - lastHit < POLLEN_DROP_S || detector.isTouchLikely();
        if (SHOOTER_SMOOTH_S <= 0 || pulled || !(dt > 0 && dt < 0.1) || Math.abs(read - was) > SMOOTH_MAX_RPM) return smoothRpm = read;
        double[] seen = detector.powerSeen(now);
        double on = seen == null ? was : model.predict(was, seen[1], dt, seen[2]);
        return smoothRpm = on + (read - on) * (1 - Math.exp(-dt / SHOOTER_SMOOTH_S));
    }
    private double smoothRpm = 0, smoothT = Double.NaN;
    /** Further off than this is not jitter: the reading counts at once. */
    private static final double SMOOTH_MAX_RPM = 130;

    private double plan(double now, boolean shooterOn, double target, double rpm, double power,
                        double voltage, FlywheelModel saved, boolean feeding, boolean held) {
        FlywheelModel model = adjust.real(saved);
        double fedBefore = now - lastFeedTime;                 // the supply stood this long before now
        if (feeding) lastFeedTime = now;
        final double read = rpm;
        rpm = smooth(now, read, model);
        rpmNow = rpm;
        // Battery for the start speed: only between bursts, so a burst's sag doesn't move it and the start is fixed once the supply starts.
        if (!feeding) rememberVolts(now, read, shooterOn ? power : 0, voltage);
        rememberTop(now, model, shooterOn ? voltage : voltage - SHOT_LIGHT_HOLD_V);
        currentAim = Double.NaN;
        if (held && !wasHeld) triggerT = now;                  // trigger pressed (shooter on)
        wasHeld = held;
        if (!shooterOn) {
            // Off: forget "ready" and "steady", or a restart with the trigger held would start the
            // supply at once on the old readiness (PR #1 review).
            if (burstActive) notFull();
            readySince = steadySince = -1;
            fullPower = startsInside = false;
            burstActive = false;
            wasFeeding = false;
            hits = 0;
            detector.reset();
            liveBurstNo = 0;
            liveTarget = 0;                                  // the driver's change (driverRpm) goes with it
            return Double.NaN;
        }

        // A burst starts when the supply starts feeding.
        if (feeding && !wasFeeding && !burstActive) {
            burstActive = true;
            feedStart = now;
            adjustBefore = adjust.state();
            fromRest = fedBefore > AGAIN_S;
            // Pollen 1: counted from the supply's start. The trigger let go and pulled again before it came: it is on its way already.
            if (fromRest || lastBurstHits > 0) movedAtTouch = line.getMoved();
            ranS = 0;
            lastBurstS = Double.NaN;
            lastBurstHits = 0;
            hits = 0;
            Arrays.fill(exits, Double.NaN);
            Arrays.fill(gapMs, Double.NaN);
            Arrays.fill(leftAt, null);
            liveBurstNo = bursts + 1;
            lastExitRpm = Double.NaN;
            readySince = steadySince = -1;
            burstRange = range;
            burstBearing = bearing;
            burstDistanceRpm = aimedRpm = getDistanceRpm();
            burstMoved = false;
            burstPlaceRpm = tagFor(target).equals("A") ? distance.rpm(range, bearing) : 0;
            burstTrim = startBatteryTrim();
            startAim = startRpm(target);
            startHold = startAim + startSag();
            for (int k = 0; k < N; k++) aims[k] = perPollen() ? pollenAim(k, target)
                    : plan != null ? startAim - window.offset(k) : Double.NaN;
            aims[0] = startAim;
            for (int k = 0; k < N; k++) most[k] = aims[k] + (perPollen() && plan != null ? plan.most[k] - plan.speeds[k] : 0);
            released = true;
            rightSpeed = false;
            holdSince = Double.NaN;
            Arrays.fill(waitMs, Double.NaN);
            Arrays.fill(releaseT, Double.NaN);
            Arrays.fill(leadMs, Double.NaN);
            Arrays.fill(earlyMs, Double.NaN);
            earlyStopT = Double.NaN;
            aheadStop = false;
            looks = 0;
            movedAtFalse = Double.NEGATIVE_INFINITY;
        }
        wasFeeding = feeding;
        if (burstActive) followSpot();
        // Driving, the next aim may be lower at once and the flywheel only coasts down: it waits at the aim, not at the most that scores.
        if (burstActive && walking && perPollen()) for (int k = hits; k < N; k++) most[k] = aims[k];

        detector.expect(adjust.getTakes() / POLLEN_TAKES_RPM, !burstActive || !AUTO_ADJUST || hits < 1 || hits >= N
                || movedOn() > 0.5 * POLLEN_TRAVEL_S[hits]);
        boolean newHit = detector.update(now, read, power, voltage, model,
                now - lastFeedTime < SHOT_FEED_WINDOW) > 0;
        if (SHOOTER_SEE_NOW) rpm = rpmNow = detector.speedNow(now, rpm, model);
        // The supply's own start pulls the flywheel down a little too: a pollen can't be SEEN this soon, even if it lay at the roller.
        if (newHit && burstActive && hits == 0 && fromRest && now - feedStart < POLLEN_FIRST_SEEN_S) {
            newHit = false;
            detector.notAPollen();
        }
        if (burstActive && newHit) learnTook = true;          // only pollen of a burst: slowing down can look like a hit
        if (!Double.isNaN(detector.getTook())) {
            if (learnTook) adjust.pollenTook(detector.getTook());
            learnTook = false;
        }
        if (burstActive && hits > 0 && SHOT_REAL_SHARE > 0 && detector.getLost() < SHOT_REAL_SHARE * POLLEN_TAKES_RPM) uncount();
        double[] seen = detector.powerSeen(now);
        adjust.wheel(now, !feeding && !burstActive && !detector.isInContact() && now - lastHit > 0.2 && now - lastFeedTime > 0.2,
                read, seen[1], seen[2], model);
        // Per-pollen: the pollen being shot (1-3) likely touches the roller - stop the supply now so
        // the next one stays back; its sure hit comes ~20 ms later and the hold goes on from there.
        boolean early = perPollen() && POLLEN_EARLY_STOP && burstActive && released && hits <= N - 2;
        // Before pollen 1 can be there, a dip is only the supply's own start pulling the battery down.
        boolean tooSoon = hits == 0 && movedOn() < POLLEN_TRAVEL_S[0] - POLLEN_FIRST_EARLY_S;
        if (early && !tooSoon && Double.isNaN(earlyStopT) && detector.isTouchLikely() && line.getMoved() - movedAtFalse >= POLLEN_STOP_AGAIN_S) earlyStopT = now;
        if (burstActive && newHit) {
            beforeHit = new BeforeHit();
            lastHitGapMs = 1000 * (now - (hits == 0 ? feedStart : lastHit));
            if (early) earlyChances++;                       // the supply ran up to this pollen's hit
            if (hits < N && !Double.isNaN(earlyStopT) && now > earlyStopT) {
                earlyMs[hits] = 1000 * (now - earlyStopT);
                sumEarlyMs += earlyMs[hits];
                nEarly++;
            }
            earlyStopT = Double.NaN;
            if (hits < N) {
                if (!Double.isNaN(releaseT[hits])) {
                    leadMs[hits] = 1000 * (now - releaseT[hits]);
                    sumLeadMs += leadMs[hits];
                    nLead++;
                }
                gapMs[hits] = lastHitGapMs;
                exits[hits] = detector.getLastImpactRpm();
                leftAt[hits] = new double[]{range, bearing, drivesTo, drivesLeft};
                lastExitRpm = exits[hits];
                // let go because its speed was right (not after the longest wait): did it get that speed?
                if (rightSpeed) adjust.left(hits, aims[hits], exits[hits]);
            }
            rightSpeed = false;
            hits++;
            looks = 0;                                       // per pollen, not per release: driving it may be held and let go again and again
            lastHit = now;
            movedAtFalse = Double.NEGATIVE_INFINITY;
            movedAtTouch = movedAt(now - POLLEN_SEEN_S);
            lastBurstS = now - triggerT;
            lastBurstHits = hits;
            if (hits < N) {                                  // per-pollen: hold the next one
                released = false;
                holdSince = now;
            }
        }

        // The pollen on its way has touched by now, and the next one sits close behind it: the supply waits until the hit is
        // seen, or the next one would follow into a slow flywheel. Not seen: on in small steps, then it runs on (a gap, a jam, no ball).
        if (perPollen() && burstActive && released && hits <= N - 2 && Double.isNaN(earlyStopT) && looks <= POLLEN_LOOKS_MORE
                && movedOn() >= (looks > 0 ? lookAt : POLLEN_TRAVEL_S[hits] + POLLEN_TRAVEL_S[hits + 1] - (walking ? POLLEN_STOP_MARGIN_WALK_S : POLLEN_STOP_MARGIN_S))) {
            earlyStopT = now;
            aheadStop = true;
            looks++;
        }

        // A likely touch with no sure hit after POLLEN_STOP_CONFIRM_S: not a pollen, run on.
        if (!Double.isNaN(earlyStopT) && (!burstActive || now - earlyStopT > (aheadStop ? POLLEN_AHEAD_WAIT_S : POLLEN_STOP_CONFIRM_S))) {
            if (burstActive && !aheadStop) {
                earlyFalse++;
                movedAtFalse = line.getMoved();
            }
            if (aheadStop) lookAt = movedOn() + POLLEN_LOOK_STEP_S;
            earlyStopT = Double.NaN;
            aheadStop = false;
        }

        // Driving, and the driver turned round or stopped: the pollen on its way waits again.
        if (walking && perPollen() && burstActive && released && hits >= 1 && hits < N
                && (walkWaits || whenHolding(speedOnArrival(now, rpm, voltage, model, hits), hits) > aims[hits] + 2 * SHOT_WALK_OVER_RPM)) {
            released = false;
            holdSince = now;
        }

        // Per-pollen: let the held pollen go once the flywheel will be at its aim on arrival.
        if (perPollen() && burstActive && !released && hits >= 1 && hits < N) {
            double aim = aims[hits];
            double at = speedOnArrival(now, rpm, voltage, model, hits);
            boolean settled = now - lastHit >= POLLEN_DROP_S;
            if (walkWaits) holdSince = now;                  // turning to the hive is not waiting for the speed
            rightSpeed = !walkWaits && at >= aim - POLLEN_TOL_RPM && whenHolding(at, hits) <= (walking ? aim + SHOT_WALK_OVER_RPM : Math.max(most[hits], aim + POLLEN_OVER_RPM));
            if (rightSpeed || settled && !walkWaits && (now - holdSince >= POLLEN_WAIT_MAX_S || stuckBelow(aim))) {
                released = true;
                waitMs[hits] = 1000 * (now - holdSince);
                releaseT[hits] = now;
                aheadStop = false;
            }
        }

        // Burst over: all pollen out (and the last one was a pollen), or trigger released.
        if (burstActive && (hits >= BALLS_PER_BURST && !detector.isUnsure() || !held)) {
            burstActive = false;
            finishBurst(target);
        }
        if (!burstActive && !feeding) liveBurstNo = 0;

        // Start speed for the next burst (re-planned between bursts only).
        if (target != liveTarget) { readySince = steadySince = -1; startsInside = false; }   // a new target: measure readiness again
        liveTarget = target;
        double top = model.steadyRpm(1.0, voltage);                    // full-power speed now
        topRpm = topRpm <= 0 ? top : 0.9 * topRpm + 0.1 * top;
        calmTopRpm = startVolts > 0 ? model.steadyRpm(1.0, startVolts) : topRpm;
        tau = model.tau();
        double[] fed = fed(POLLEN_TRAVEL_S[1], 0, model, voltage, top);
        feedS = fed[0];
        feedLoss = fed[1];
        fed = fed(POLLEN_TRAVEL_S[0], INTAKE_PUSH_S > 0 ? INTAKE_PUSH_POWER : 0, model, voltage, top);
        startFeedS = fed[0];
        startFeedLoss = fed[1];
        // Again at once when the battery recovers (the robot stops driving): the flywheel then gets its new speed in time.
        if (!burstActive && (now - planT > 0.25 || !tagFor(target).equals(planTag) || Math.abs(topRpm - planTop) > PLAN_AGAIN_RPM)) {
            planTop = topRpm;
            ShotWindow.Plan before = planT >= 0 && tagFor(target).equals(planTag) ? plan : null;      // (planT < 0: the window changed)
            planTag = tagFor(target);
            plan = !MODEL_CONTROL ? null
                    // the window counts in the wall's rpm, so the flywheel's limits do too
                    : perPollen() ? planFor(planTag, reachStart() - getDistanceRpm(), reach() - getDistanceRpm(), before)
                    : window.plan(planTag, reachStart() + 30);   // plan: at most top - 30
            planT = now;
            // The same plan with no battery limit: what the battery costs (driver warning).
            ShotWindow.Plan free = plan == null ? null
                    : perPollen() ? planFor(planTag, SHOOTER_MAX_RPM, SHOOTER_MAX_RPM)
                    : window.plan(planTag, SHOOTER_MAX_RPM);
            freeStart = free == null ? Double.NaN : free.start;
            batteryCostIn = free == null ? 0 : Math.max(0, free.expectedIn - plan.expectedIn);
        }

        // Trigger not held: wait at the start speed (SHOOTER_WAIT_AT_START), or plain PIDF on the target.
        if (!MODEL_CONTROL || (!held && (!SHOOTER_WAIT_AT_START || burstActive || feeding))) {
            readySince = steadySince = -1;
            startsInside = false;
            return Double.NaN;
        }
        // Steady: the measured speed has not moved one speed step (43 rpm) since steadySince.
        if (steadySince < 0 || Math.abs(rpm - steadyRpm) > 45) {
            steadySince = now;
            steadyRpm = rpm;
        }
        fullPower = startsInside = false;
        if (!burstActive && !feeding) {                     // spin-up: full power to the start speed, then hold it
            currentAim = startRpm(target) + startSag();
            if (Math.abs(rpm - currentAim) > BURST_READY_TOL_RPM) readySince = -1;
            else if (readySince < 0) readySince = now;
            fullPower = rpm < currentAim - 15;
            // No need to wait for the start speed itself: from 200 rpm lower the flywheel wins the speed back faster later on.
            startsInside = perPollen() && plan != null && topRpm > 0 && rpm <= currentAim + BURST_READY_TOL_RPM
                    && speedOnArrival(now, rpm, voltage, model, 0) >= startRpm(target) - (plan.start - plan.least);
            return fullPower ? 1.0 : hold(model, currentAim, rpm, voltage);
        }
        if (!feeding) return Double.NaN;
        // All 4 counted and the trigger still held: on at pollen 4's aim. One may have been counted twice, and the next burst
        // starts from about there; the A / Y speed itself is up to 600 rpm higher.
        currentAim = startAim;
        if (hits == 0) {
            // Pollen 1 starts squeezing ~0.1 s before it is detected, and every bit of speed it
            // lacks is missing for pollen 2-4 too: FULL power up to the start speed, then hold it.
            return rpm < startHold - 15 ? 1.0 : hold(model, startHold, rpm, voltage);
        }
        if (perPollen()) {
            // Each pollen its own aim: the supply lets it go there. The flywheel speeds on at full power to the highest that
            // scores as well: a late pollen then leaves the next one less to win back.
            currentAim = aims[Math.min(hits, N - 1)];
            double up = hits < N ? goal(hits) : aims[N - 1];
            fullPower = rpm < up - (SHOOTER_SEE_NOW ? POLLEN_FULL_UNTIL_RPM : 15);
            return fullPower ? 1.0 : hold(model, up, rpm, voltage);
        }
        double u;
        if (plan != null) {
            u = 1.0;                                        // the plan counts on full power
            currentAim = aims[Math.min(hits, N - 1)];
        } else {
            double left = lastHit + BURST_GAP_S - now;
            u = left > 0.015 ? model.powerToReach(target, rpm, left, voltage) : hold(model, target, rpm, voltage);
            // Pollen come ~75 ms apart and the flywheel can only coast down (FLOAT): cutting power
            // mid-burst never slows it in time, it only leaves less speed for the next pollen.
            u = Math.max(u, Math.min(1, model.holdPower(target) * NOMINAL_VOLTAGE / voltage));
        }
        // Never above the start speed: a late pollen must not leave faster than pollen 1.
        return rpm < startAim - 15 ? u : Math.min(u, hold(model, startAim, rpm, voltage));
    }

    /** Everything a counted hit changes, as it was before it. */
    private final class BeforeHit {
        final double hitT = lastHit, touch = movedAtTouch, burstS = lastBurstS, gap = lastHitGapMs, exit = lastExitRpm, hold = holdSince,
                notHere = movedAtFalse, look = lookAt, leadSum = sumLeadMs, earlySum = sumEarlyMs;
        final int lead = nLead, early = nEarly, chances = earlyChances, looked = looks;
        final boolean let = released, right = rightSpeed;
        final double[] adjusted = adjust.state();
    }
    private BeforeHit beforeHit;

    /**
     * The last hit took no speed from the flywheel: the reading's jitter looked like a pollen, or one pollen like two (24 Dec 2026: in 10
     * of 73 real bursts). Back to before it, or the robot is one ahead and the last pollen leaves without its aim.
     */
    private void uncount() {
        detector.takeBack();
        hits--;
        falseHits++;
        if (hits < N) exits[hits] = gapMs[hits] = earlyMs[hits] = leadMs[hits] = Double.NaN;
        BeforeHit b = beforeHit;
        lastHit = b.hitT;
        movedAtTouch = b.touch;
        lastBurstS = b.burstS;
        lastHitGapMs = b.gap;
        lastExitRpm = b.exit;
        holdSince = b.hold;
        sumLeadMs = b.leadSum;
        nLead = b.lead;
        sumEarlyMs = b.earlySum;
        nEarly = b.early;
        earlyChances = b.chances;
        released = b.let;
        rightSpeed = b.right;
        looks = b.looked;
        lookAt = b.look;
        movedAtFalse = b.notHere;
        lastBurstHits = hits;
        adjust.back(b.adjusted);
        aheadStop = false;
        earlyStopT = Double.NaN;
        if (released) movedAtFalse = line.getMoved();        // the same dip must not stop the supply again
    }
    private int falseHits = 0;

    /** Every pollen's own speed for a burst with this battery (ShotWindow.planPerPollen), in the wall's rpm. */
    private ShotWindow.Plan planFor(String tag, double maxStart, double maxRest) {
        return planFor(tag, maxStart, maxRest, null);
    }
    private ShotWindow.Plan planFor(String tag, double maxStart, double maxRest, ShotWindow.Plan now) {
        double top = calmTopRpm > 0 ? calmTopRpm : 5000;
        // While the supply starts the battery sags: the speed the flywheel would then go to
        return window.planPerPollen(tag, maxStart, maxRest, top - getDistanceRpm(), tau, top - feedLoss - getDistanceRpm(), feedS,
                followsDistance() ? distance.narrower(range, bearing) : 0, giveUp(), now);
    }

    /** topRpm while the flywheel holds its speed: spinning up it pulls the battery down itself, and a plan made with that changes when it gets there. */
    private double calmTopRpm = 0;

    /** How much of the chance the plan may give up for time: on a weak battery nearly nothing (BURST_GIVE_UP). */
    double giveUp() { return BURST_GIVE_UP_WEAK + strength() * (BURST_GIVE_UP - BURST_GIVE_UP_WEAK); }

    /** The battery at rest: 0 = weak (BURST_WEAK_V or less), 1 = strong (BURST_STRONG_V or more). */
    public double strength() { return Range.clip((startVolts + SHOT_LIGHT_HOLD_V - BURST_WEAK_V) / (BURST_STRONG_V - BURST_WEAK_V), 0, 1); }

    /** The supply starts and brings a pollen from this far: {how long that takes (s), how much lower the flywheel's top speed is}. */
    private double[] fed(double far, double push, FlywheelModel model, double voltage, double top) {
        double[] r = new FeedMotor().arrive(far, model, 4000, 9999, voltage, push);
        double e = Math.exp(-r[0] / tau);
        return new double[]{r[0], top - (r[1] - 4000 * e) / (1 - e)};
    }

    /** How much speed the flywheel loses between the supply's start and pollen 1 at full power (rpm), as far as it can wait faster. */
    private double startSag() {
        if (!perPollen() || topRpm <= 0 || plan == null) return 0;
        double aim = startRpm(liveTarget), lost = (aim - (topRpm - startFeedLoss)) * (Math.exp(startFeedS / tau) - 1);
        return Range.clip(lost, 0, Math.max(0, topRpm - START_SPARE_RPM - aim));
    }
    private static final double START_SPARE_RPM = 60;
    /** Still climbing to the start speed, but pollen 1 would already arrive inside the good part of its window. */
    private boolean startsInside = false;

    /** The most pollen 1 (the start speed) may aim for, BURST_START_HEADROOM_RPM below full power. */
    private double reachStart() {
        return topRpm > 0 ? topRpm - BURST_START_HEADROOM_RPM : SHOOTER_MAX_RPM;
    }

    private double startRpm(double target) {
        double max = MODEL_CONTROL ? reachStart() : SHOOTER_MAX_RPM;
        if (perPollen()) return pollenAim(0, target);
        return Range.clip((plan != null ? plan.start + driverRpm(target) : target + BURST_START_BOOST_RPM) - startBatteryTrim(),
                0, Math.min(max, SHOOTER_MAX_RPM));
    }

    /** Per-pollen: the most pollen 2-4 may aim for, POLLEN_HEADROOM_RPM below full power now. */
    private double reach() {
        return topRpm > 0 ? topRpm - (walking ? POLLEN_HEADROOM_WALK_RPM : POLLEN_HEADROOM_RPM) : SHOOTER_MAX_RPM;
    }

    /**
     * Per-pollen aim of pollen k: the window's best speed for it (no window yet: the A / Y speed),
     * plus its trim, the driver's change and the distance's, minus the high-battery trim; at most what the flywheel can reach.
     */
    private double pollenAim(int k, double target) {
        double base = plan != null ? plan.speeds[k] + driverRpm(target) : target;
        double max = k == 0 ? reachStart() : reach();
        return Range.clip(base + getDistanceRpm() + POLLEN_TRIM_RPM[k] - startBatteryTrim(), 0, Math.min(max, SHOOTER_MAX_RPM));
    }

    private static double hold(FlywheelModel model, double aim, double rpm, double voltage) {
        return Range.clip((model.holdPower(aim) + model.kP() * (aim - rpm)) * NOMINAL_VOLTAGE / voltage, 0, 1);
    }

    /** True while a pollen is (or just was) touching the flywheel (log column "dist"). */
    public boolean isDisturbed() {
        return isDisturbed(now());
    }

    public boolean isDisturbed(double now) {
        return burstActive || detector.isInContact() || now - lastHit < 0.15;
    }

    /** The robot drives during the burst: the pollen that haven't left yet get the speed for where it is now. */
    private void followSpot() {
        double a = Math.toRadians(bearing), b = Math.toRadians(burstBearing);
        if (Math.hypot(range * Math.cos(a) - burstRange * Math.cos(b), range * Math.sin(a) - burstRange * Math.sin(b)) > SAME_SPOT_IN
                || Math.abs(driveRpm) > POLLEN_OVER_RPM) burstMoved = true;     // a short push is not driving
        double change = followsDistance() ? getDistanceRpm() - aimedRpm : 0;
        if (Math.abs(change) < 10) return;                   // standing, it stays as it was planned
        aimedRpm += change;
        for (int k = hits; k < N; k++) {
            double to = Math.min(aims[k] + change, Math.min(k == 0 ? reachStart() : reach(), SHOOTER_MAX_RPM));
            most[k] += to - aims[k];
            aims[k] = to;
        }
        if (hits == 0) {
            startHold += aims[0] - startAim;
            startAim = aims[0];
        }
    }

    /** Not all 4 pollen: nothing is adjusted from it. */
    private void notFull() {
        adjust.back(adjustBefore);
        learnTook = false;                                   // the last one's too, when its hit is over
    }

    private void finishBurst(double target) {
        int got = Math.min(hits, N);
        if (got < N) notFull();
        if (got < 1) {
            lastAction = "No pollen detected";
            return;
        }
        bursts++;
        shot += got;
        lastExits = exits.clone();
        lastAims = aims.clone();
        lastWaitMs = waitMs.clone();
        lastLeadMs = leadMs.clone();
        lastEarlyMs = earlyMs.clone();
        if (pollenLog != null) {
            for (int k = 0; k < N; k++) {
                pollenLog.pollen(now(), bursts, k + 1, aims[k], perPollen() ? POLLEN_TRIM_RPM[k] : Double.NaN,
                        exits[k], gapMs[k], waitMs[k], leadMs[k], startVolts, target, earlyMs[k],
                        burstRange, burstBearing, burstDistanceRpm,
                        adjust.getTakes(), adjust.getStrength(), adjust.getExtra(k), leftAt[k]);
            }
        }
        lastCounted = got;
        lastAdjustBefore = adjustBefore;
        lastGapMs = gapMs.clone();
        lastTarget = target;
        lastRange = burstRange;
        lastBearing = burstBearing;
        lastPlaceRpm = burstPlaceRpm;
        lastTrim = burstTrim;
        lastMoved = burstMoved;
        lastLeftAt = leftAt.clone();
        lastTag = planTag;                                   // planTag is fixed while a burst runs
        if (got == N) keepAdjust();
        lastAction = got + " pollen in " + getLastBurstInfo() + (got < N ? " - not all 4: nothing adjusted or learned" : " - report them on gamepad 2 (all 4 in: only RB)");
    }

    // ================================================================ gamepad 2 report = learning

    /**
     * A report of the last burst (IN / LOW / HIGH / MISS per pollen). THE ONLY LEARNING of where they land: the
     * reported pollen go into the scoring window, which then plans the next start speed.
     * A second report of the same burst replaces the first.
     */
    public void applyReport(BallReport.Status[] st) {
        int reported = 0, in = 0;
        int[] codes = new int[N];
        for (int i = 0; i < N; i++) {
            BallReport.Status x = i < st.length ? st[i] : BallReport.Status.NONE;
            codes[i] = x == BallReport.Status.IN ? ShotWindow.IN : x == BallReport.Status.LOW ? ShotWindow.LOW
                     : x == BallReport.Status.HIGH ? ShotWindow.HIGH : Integer.MIN_VALUE;
            if (codes[i] != Integer.MIN_VALUE) reported++;
            if (x == BallReport.Status.IN) in++;
        }
        if (reported == 0 || bursts == 0) {
            lastAction = bursts == 0 ? "Report: shoot a burst first" : "Report: nothing reported (MISS is ignored)";
            return;
        }
        lastIn = in;
        lastReported = reported;
        if (scoredBurst != bursts) {                         // a re-report doesn't count twice
            scoredBurst = bursts;
            boolean missed = false;                          // 3 of 3 is not 4 of 4, but no miss either
            for (BallReport.Status x : st) missed |= x != BallReport.Status.IN && x != BallReport.Status.NONE;
            if (missed) perfectStreak = 0; else if (in == N) perfectStreak++;
            bestStreak = Math.max(bestStreak, perfectStreak);
        } else if (countedCodes != null) {
            count(countedCodes, -1);                         // a re-report replaces the counts
        }
        count(codes, +1);
        countedCodes = codes.clone();
        if (pollenLog != null) pollenLog.report(now(), bursts, st);

        String tag = lastTag != null ? lastTag : tagFor(lastTarget);
        boolean again = learnedBurst == bursts;              // replaces this burst's earlier report
        tell = null;
        if (again) goBack(steps.pollLast());
        double share = tag.equals("A") ? DistanceSpeed.wallShare(lastRange, lastBearing) : 1;
        int drove = 0;
        for (double[] p : lastLeftAt) if (p != null && DrivingSpeed.drove(p[2], p[3])) drove++;
        final boolean toDriving = tag.equals("A") && drove >= DROVE_FROM;
        final boolean toWindow = !toDriving && share > 0,
                toPlace = !toDriving && tag.equals("A") && share < SAME_AS_WALL && DistanceSpeed.canScore(lastRange, lastBearing);
        boolean full = lastCounted == N;
        for (int i = 0; i < N; i++) full &= i < st.length && st[i] != BallReport.Status.NONE;
        String why = !full ? String.format(Locale.US, "not a full burst (%d counted, %d reported)", lastCounted, reported)
                : toDriving ? null
                : lastMoved && tag.equals("A") ? "the robot moved while it shot"
                : toWindow || toPlace ? null : Double.isNaN(lastRange + lastBearing)
                ? "no position, so nobody knows where that burst was shot from"
                : String.format(Locale.US, "the position says %.0f in, %+.0f deg, and nothing goes in from there", lastRange, lastBearing);
        if (why != null) {
            if (again) learnedReports--;
            learnedBurst = -1;
            lastAction = String.format(Locale.US, "Report %d/%d IN counted, NOT learned: %s", in, reported, why);
            return;
        }
        if (!again) learnedReports++;
        learnedBurst = bursts;
        steps.addLast(new Step(bursts, tag, codes.clone(), lastAdjustBefore));
        if (steps.size() > STEPS_BACK) steps.pollFirst();
        final double range = lastRange, bearing = lastBearing;
        // Learned as at a normal battery: the aims take the trim off again. And the window counts in the wall's rpm.
        final double[] speeds = lastExits.clone();
        for (int k = 0; k < N; k++) speeds[k] += lastTrim;
        final double[] wallSpeeds = speeds.clone();
        for (int k = 0; k < N; k++) wallSpeeds[k] -= lastPlaceRpm;
        final String learnedText = String.format(Locale.US, "Report %d/%d IN learned", in, reported);
        lastAction = learnedText + "...";
        final double was = distance.rpm(range, bearing);
        final double[][] places = lastLeftAt;
        tell = () -> {
            if (toDriving) return learnedText + " for shots WHILE DRIVING only: " + driving.describe(range);
            String here = toPlace ? String.format(Locale.US, " for %.0f in, %+.0f deg: %+.0f rpm there%s", range, bearing,
                    distance.rpm(range, bearing) - was, toWindow ? "" : " (wall speeds unchanged)") : "";
            if (!toWindow) return learnedText + here;
            ShotWindow.Plan p = perPollen() ? planFor(tag, reachStart(), reach()) : window.plan(tag, reachStart() + 30);
            return learnedText + here + (p == null ? " - window " + tag + " needs an IN first"
                    : perPollen()
                    ? String.format(Locale.US, ". Window %.0f-%.0f -> next aims %.0f %.0f %.0f %.0f (+trims), expect %.1f IN",
                            p.lo, p.hi, p.speeds[0], p.speeds[1], p.speeds[2], p.speeds[3], p.expectedIn)
                    : String.format(Locale.US, ". Window %.0f-%.0f -> next start %.0f, expect %.1f IN", p.lo, p.hi, p.start, p.expectedIn));
        };
        teach(tag, () -> {
            before.addLast(new Object[]{learner.copy(), placeLearner.copy(), drivingLearner.copy()});
            if (before.size() > STEPS_BACK) before.pollFirst();
            if (toDriving) {
                drivingLearner.learn(places, codes, speeds);
                return;
            }
            double changed = learner.changed(tag, codes, wallSpeeds, tag.equals("A") ? placeLearner.narrower(range, bearing) : 0);
            if (toWindow) {
                learner.fade(tag, 1 - FADES * changed * share);
                learner.learn(tag, codes, wallSpeeds, share);
            }
            if (tag.equals("A") && !Double.isNaN(range + bearing)) placeLearner.fade(range, bearing, share, changed);
            if (tag.equals("A")) drivingLearner.fade(share * changed);
            if (toPlace) placeLearner.learn(range, bearing, codes, speeds);
        });
    }
    /** From this share on (DistanceSpeed.wallShare) a burst was shot at the wall itself: only the window learns. */
    private static final double SAME_AS_WALL = 0.9;

    /** What the shooter adjusted by itself is still there after the robot was switched off. */
    private void keepAdjust() {
        if (!AUTO_ADJUST || !ShooterGainStore.persist) return;
        final String text = adjust.text();                   // now: the loop goes on changing it
        inBackground(() -> AutoAdjust.save(text));
    }

    /** The learners as they were before this report. */
    private void goBack(Step step) {
        teach(step.tag, () -> {
            Object[] old = before.pollLast();
            learner = (ShotWindow) old[0];
            placeLearner = (DistanceSpeed) old[1];
            drivingLearner = (DrivingSpeed) old[2];
        });
    }

    /** Per-pollen counter: adds (+1) or takes back (-1) one report's IN / LOW / HIGH per pollen. */
    private void count(int[] codes, int d) {
        for (int k = 0; k < N; k++) {
            if (codes[k] == ShotWindow.IN) inN[k] += d;
            else if (codes[k] == ShotWindow.LOW) lowN[k] += d;
            else if (codes[k] == ShotWindow.HIGH) highN[k] += d;
        }
    }

    /**
     * Back to how it was before the last learned report: the window, the places, and what AutoAdjust took from that burst and
     * the ones after it. Pressed again: one report further back (this run's, at most STEPS_BACK).
     */
    public void undoReport() {
        Step step = steps.pollLast();
        if (step == null) {                                  // no report: what the last burst adjusted by itself
            adjust.back(lastAdjustBefore);
            keepAdjust();
            lastAction = "No learned report to undo" + (bursts > 0 ? ": auto adjust as it was before the last burst" : "");
            return;
        }
        if (step.burst == scoredBurst) countedCodes = null;
        count(step.codes, -1);
        if (pollenLog != null) pollenLog.undo(now(), step.burst);
        learnedBurst = -1;
        adjust.back(step.adjust);
        lastAdjustBefore = step.adjust;
        keepAdjust();
        learnedReports--;
        goBack(step);
        lastAction = String.format(Locale.US, "UNDONE: everything as it was before burst %d (%s)", step.burst,
                steps.isEmpty() ? "nothing more to undo" : "again = before burst " + steps.peekLast().burst);
        tell = null;
    }

    /** Gamepad 2 left trigger + A (far = false) or Y (far = true) was pressed: plan from and learn into that window. */
    public void setPreset(boolean far) {
        preset = far ? "Y" : "A";
    }

    /** Window: the A / Y button pressed (setPreset); none pressed: Y only at exactly the far speed. */
    private String tagFor(double target) {
        if (preset != null) return preset;
        return Math.abs(target - SHOOTER_FAR_RPM) < 1 && Math.abs(target - SHOOTER_NEAR_RPM) >= 1 ? "Y" : "A";
    }

    // ================================================================ status

    /** One-line summary of the window and its plan, for the init screen. */
    public String describeWindow(double target) {
        String tag = tagFor(target);
        if (!window.known(tag)) return "scoring window " + tag + ": no IN reported yet (start = target "
                + String.format(Locale.US, "%+.0f)", BURST_START_BOOST_RPM);
        ShotWindow.Plan p = perPollen()
                ? planFor(tag, topRpm > 0 ? reachStart() : SHOOTER_MAX_RPM, topRpm > 0 ? reach() : SHOOTER_MAX_RPM)
                : window.plan(tag, topRpm > 0 ? reachStart() + 30 : target + 200);
        return String.format(Locale.US, "scoring window %s: %.0f-%.0f rpm (19 Dec base + %d own reported pollen) | pollen 2-4 leave -%.0f -%.0f -%.0f"
                        + " | pollen 1-4 land as if %+.0f %+.0f %+.0f %+.0f rpm%s",
                tag, window.lo(tag), window.hi(tag), window.ownCount(tag),
                window.offset(1), window.offset(2), window.offset(3),
                window.shift(tag, 0), window.shift(tag, 1), window.shift(tag, 2), window.shift(tag, 3),
                p == null ? "" : perPollen()
                        ? String.format(Locale.US, " | aims %.0f %.0f %.0f %.0f (+trims)", p.speeds[0], p.speeds[1], p.speeds[2], p.speeds[3])
                        : String.format(Locale.US, " | start %.0f", p.start));
    }

    public void addTelemetry(Telemetry t, FlywheelModel model) {
        t.addLine(String.format(Locale.US, "MODEL CONTROL %s | %s", MODEL_CONTROL ? "ON" : "OFF (gp2 both triggers)", model.describe()));
        t.addLine(String.format(Locale.US, "  gains kF %.7f kP %.6f kS %.3f", SHOOTER_KF, SHOOTER_KP, SHOOTER_KS));
        if (perPollen()) {
            t.addLine(plan != null
                    ? String.format(Locale.US, "  PER-POLLEN | WINDOW %s %.0f-%.0f | top speed now %.0f | %.1f of 4 expected IN",
                            planTag, plan.lo, plan.hi, topRpm, plan.expectedIn)
                    : String.format(Locale.US, "  PER-POLLEN | no window for %s yet: aims = target + trim | top speed now %.0f",
                            planTag, topRpm));
            t.addLine(followsDistance()
                    ? String.format(Locale.US, "  SPEED BY DISTANCE: %.0f in, %+.0f deg -> %+.0f rpm from the wall's speeds%s",
                            range, bearing, getDistanceRpm(), getShortRpm() > 0
                                    ? String.format(Locale.US, " | !! %.0f rpm more than this battery gives", getShortRpm()) : "")
                    : "  Speed by distance OFF: the wall's speeds");
            t.addLine("  while driving: " + driving.describe(Double.isNaN(range) ? 40 : range));
            t.addLine("  pollen   aim  trim  last  wait   IN/LOW/HIGH");
            for (int k = 0; k < N; k++) {
                t.addLine(String.format(Locale.US, "    %d    %5.0f %+5.0f %5s %5s   %3d/%3d/%3d", k + 1,
                        pollenAim(k, liveTarget), POLLEN_TRIM_RPM[k],
                        Double.isNaN(lastExits[k]) ? "--" : String.format(Locale.US, "%.0f", lastExits[k]),
                        Double.isNaN(lastWaitMs[k]) ? "--" : String.format(Locale.US, "%.0f", lastWaitMs[k]),
                        inN[k], lowN[k], highN[k]));
            }
            t.addLine("  " + adjust.describe());
            t.addLine("  (gp2 dpad L/R = pollen, U/D = its trim) | last burst " + getLastBurstInfo());
            if (nLead > 0) {
                t.addLine(String.format(Locale.US, "  supply restart -> hit seen: avg %.0f ms over %d pollen (last %s %s %s)",
                        sumLeadMs / nLead, nLead, ms(lastLeadMs[1]), ms(lastLeadMs[2]), ms(lastLeadMs[3])));
            }
            if (POLLEN_EARLY_STOP && earlyChances > 0) {
                t.addLine(String.format(Locale.US, "  supply stopped before the hit was sure: %d of %d pollen 1-3, avg %s before the hit"
                                + " (last %s %s %s) | no pollen came: %d",
                        nEarly, earlyChances, ms(nEarly > 0 ? sumEarlyMs / nEarly : Double.NaN),
                        ms(lastEarlyMs[0]), ms(lastEarlyMs[1]), ms(lastEarlyMs[2]), earlyFalse));
            }
        } else if (plan != null) {
            StringBuilder sp = new StringBuilder();
            for (int k = 0; k < N; k++) sp.append(String.format(Locale.US, " %.0f(%2.0f%%)", plan.speeds[k], 100 * plan.chance[k]));
            t.addLine(String.format(Locale.US, "  WINDOW %s %.0f-%.0f | top speed now %.0f | supply nonstop, full power",
                    planTag, plan.lo, plan.hi, topRpm));
            t.addLine("  plan rpm (chance IN):" + sp);
            t.addLine(String.format(Locale.US, "  -> %.1f of 4 expected IN | last burst %s", plan.expectedIn, getLastBurstInfo()));
        } else {
            t.addLine(String.format(Locale.US, "  no window for %s yet: start = target %+.0f | top speed now %.0f",
                    planTag, BURST_START_BOOST_RPM, topRpm));
        }
        if (batteryCostIn >= BATTERY_WARN_IN) {
            t.addLine(String.format(Locale.US, "  !! BATTERY %.2f V: full power can't reach the best start speed - costs ~%.1f IN"
                    + " per burst. Use a charged battery (13 V+)", startVolts, batteryCostIn));
        }
        if (now() - stuckT < 60) {
            t.addLine(String.format(Locale.US, "  !! FLYWHEEL WEAK: full power stopped %.0f rpm below the start speed - roller"
                    + " rubbing or weak battery? Fix it, then run Shooter Test + Log", stuckShortRpm));
        }
        if (lastIn >= 0) {
            t.addLine(String.format(Locale.US, "Score: last %d/%d IN | 4/4 streak %d (best %d)",
                    lastIn, lastReported, perfectStreak, bestStreak));
        }
        if (bursts > 0) {
            StringBuilder ex = new StringBuilder(), gp = new StringBuilder();
            for (int i = 0; i < N; i++) {
                ex.append(Double.isNaN(lastExits[i]) ? "    --" : String.format(Locale.US, " %5.0f", lastExits[i]));
                gp.append(Double.isNaN(lastGapMs[i]) ? "    --" : String.format(Locale.US, " %5.0f", lastGapMs[i]));
            }
            t.addLine(String.format(Locale.US, "Burst %d @ %.0f: rpm%s | gaps ms%s", bursts, lastTarget, ex, gp));
        }
        t.addLine("Action: " + lastAction);
    }

    public String getStartTrimInfo() {
        return String.format(Locale.US, "-%.0f rpm (battery %.2f V, none at %.1f V and below)",
                startBatteryTrim(), startVolts, BATTERY_START_REF_V);
    }

    /** What the shooter adjusted by itself (AutoAdjust). */
    public AutoAdjust getAdjust() { return adjust; }

    public int getBurstsDone() { return bursts; }
    /** Pollen that have left in the burst that still runs; 0 = none runs. It counts as finished only once the last hit is sure. */
    public int getLiveCount() { return burstActive ? Math.min(hits, N) : 0; }
    /** Pollen shot in this run, those of a running burst too. */
    public int getShot() { return shot + getLiveCount(); }
    /** Pollen counted in the last burst. */
    public int getLastCounted() { return bursts > 0 ? lastCounted : 0; }
    /** How many of this run's bursts have taught something: reported, and not undone. */
    public int getLearnedReports() { return learnedReports; }
    /** Burst number for the log while its supply is still running, else 0. */
    public int getLogBurst() { return liveBurstNo; }
    /** RPM right before the last pollen hit (its exit speed). */
    public double getLastExit() { return lastExitRpm; }
    /** The speeds of the last finished burst, and the last four the window has learned (tests). */
    double[] getLastExits() { return lastExits.clone(); }
    double[] learnedSpeeds() { return window.newest(N); }
    /** ms between the last detected pollen and the one before it (pollen 1: since the supply started). */
    public double getLastHitGapMs() { return lastHitGapMs; }
    /** The last burst's planned speed per pollen (rpm, as the robot sees it; NaN without a window). */
    public double[] getAims() { return aims.clone(); }
    /** The last finished burst: ms the supply held each pollen (NaN: not held / pollen 1). */
    public double[] getLastWaitMs() { return lastWaitMs.clone(); }
    /** Planned speed for the next pollen, NaN when not planning. */
    public double getCurrentAim() { return currentAim; }

    private double previewRpm = Double.NaN;

    /** How much higher this robot's window at the wall lies than the one of the preset tables (rpm; 0 while it knows none). */
    public double aheadOfTables() {
        return window.known("A") ? (window.lo("A") + window.hi("A")) / 2 - SimShotDatabase.WALL_RPM : 0;
    }

    /** Preview A before spin-up, then remember the last first-pollen aim through shooter stops. */
    public double getShotStartRpm(double target) {
        if (target <= 0 && followsDistance()) {
            previewRpm = freeStart + getDistanceRpm() + POLLEN_TRIM_RPM[0];
        } else if (target > 0) {
            previewRpm = MODEL_CONTROL ? (burstActive ? startAim : startRpm(target)) : target;
        } else if (Double.isNaN(previewRpm)) {
            ShotWindow.Plan initial = MODEL_CONTROL && perPollen()
                    ? planFor("A", SHOOTER_MAX_RPM, SHOOTER_MAX_RPM) : null;
            previewRpm = initial == null ? SHOOTER_NEAR_RPM : initial.start;
        }
        return previewRpm;
    }
    public String getLastAction() { return lastAction; }
    /** 0-based index of the next pollen in the current burst. */
    public int getNextBall() { return Math.min(hits, N); }
    /** Pollen of this burst that have really left: one just seen counts once it is sure (60 ms). */
    public int getGone() { return Math.min(burstActive && hits > 0 && detector.isUnsure() ? hits - 1 : hits, N); }
    /** Counts of this run that turned out to be no pollen. */
    public int getFalseHits() { return falseHits; }

    private static String ms(double v) { return Double.isNaN(v) ? "--" : String.format(Locale.US, "%.0f", v); }

    /** Early stops (POLLEN_EARLY_STOP): pollen 1-3 stopped early, chances, avg ms before the hit, false. */
    public int getEarlyStops() { return nEarly; }
    public int getEarlyChances() { return earlyChances; }
    public double getAvgEarlyMs() { return nEarly > 0 ? sumEarlyMs / nEarly : Double.NaN; }
    public int getEarlyFalse() { return earlyFalse; }

    private static double[] nan() {
        double[] a = new double[N];
        Arrays.fill(a, Double.NaN);
        return a;
    }
}
