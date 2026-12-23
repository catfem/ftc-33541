package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.control.FlywheelModel;
import org.firstinspires.ftc.teamcode.subsystems.DistanceSpeed;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.Locale;
import java.util.function.DoubleSupplier;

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
 * learned). Fixed when a burst starts. No spot, the Y speed, or no window yet: the wall's aims.
 *
 * AUTO ADJUST (AutoAdjust, 23 Dec 2026): how much speed a pollen takes, how hard the flywheel's motor pushes and how much
 * longer a pollen must wait that leaves too slow are measured in every burst and used at once.
 *
 * LEARNING where the pollen land: only a gamepad 2 report (applyReport) does that: the reported pollen go into
 * the scoring window (edges + burst shape), which plans the next start speed. A burst on its own
 * never changes the window. A burst shot away from the wall teaches its distance (DistanceSpeed), not the
 * window. A second report of the same burst replaces the first; undoReport takes it back.
 * A burst with fewer than 4 pollen counted teaches pollen 1 only (two pollen close together can
 * look like one hit, and then the later speeds belong to the wrong pollen).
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
    private final ShotWindow window = new ShotWindow();
    private ShotWindow.Plan plan = null;
    private String planTag = "A";
    /**
     * A or Y: the shooter button that picked the speed (gamepad 1 A / Y) = the scoring window the
     * bursts plan from and the reports teach. Kept through dpad +/- changes. null = from the
     * target (Y only at exactly SHOOTER_FAR_RPM), as in Auto and the Shooter Test.
     */
    private String preset = null;
    /** The window the last burst was planned from: its report teaches that window. */
    private String lastTag = null;
    private static final double PLAN_AGAIN_RPM = 30;
    private double planT = -10, planTop = 0, topRpm = 0, tau = 0.36, liveTarget = 0;
    /** Pollen 1's best speed at the wall if the battery had no limit (NaN: no window). */
    private double freeStart = Double.NaN;

    // ---- speed by distance: where the robot stands (NaN: unknown), and where the last burst was shot
    private final DistanceSpeed distance = new DistanceSpeed();
    private double range = Double.NaN, bearing = Double.NaN;
    private double burstRange = Double.NaN, burstBearing = Double.NaN, burstDistanceRpm = 0;
    private double lastRange = Double.NaN, lastBearing = Double.NaN, lastDistanceRpm = 0;
    private boolean learnedDistance = false, aKnown = false;

    // ---- battery (start-speed trim) and the flywheel now
    private double startVolts = 0, rpmNow = 0;

    // ---- the burst in progress
    private boolean burstActive = false, wasFeeding = false;
    private double feedStart, lastHit = -100, lastFeedTime = -100;
    private int hits = 0, liveBurstNo = 0;
    private final double[] exits = nan(), gapMs = nan(), aims = nan();
    private double lastExitRpm = Double.NaN, lastHitGapMs = Double.NaN, currentAim = Double.NaN;
    /** This burst's start speed (pollen 1, and the most any later pollen may leave at). */
    private double startAim = Double.NaN;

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
    private int bursts = 0, learnedBurst = -1, scoredBurst = -1;
    private double[] lastExits = nan(), lastGapMs = nan();
    private double lastTarget = 0;
    private boolean lastUnsure = false;

    // ---- per-pollen control (BURST_PER_POLLEN): the supply may bring the next pollen
    private boolean released = true;
    private double holdSince = Double.NaN;
    /** The pollen on its way was let go because the flywheel would be at its aim. */
    private boolean rightSpeed = false;
    /** ms the supply held each pollen before letting it go (pollen 1: NaN, it waits at the start). */
    private final double[] waitMs = nan();
    /** Supply let pollen k go at releaseT[k]; its hit was seen leadMs[k] later (POLLEN_LEAD_S + ~40 ms). */
    private final double[] releaseT = nan(), leadMs = nan();
    private double[] lastLeadMs = nan();
    /** Supply stopped early on a likely touch at earlyStopT (NaN: not now, POLLEN_EARLY_STOP). */
    private double earlyStopT = Double.NaN;
    /** ms the supply stopped before each pollen's hit was sure (NaN: no early stop for it). */
    private final double[] earlyMs = nan();
    private double[] lastEarlyMs = nan();
    private double sumEarlyMs = 0;
    private int nEarly = 0, earlyFalse = 0, earlyChances = 0;
    // Stop ahead (POLLEN_STOP_AHEAD). How long the supply has run in total (s): now, over the last third of a second, and
    // up to the last pollen's touch.
    private final ArrayDeque<double[]> ranBefore = new ArrayDeque<>();
    private double ranS = 0, ranAtTouch = 0, ranT = Double.NaN;
    private boolean supplyRuns = false;
    /** The supply stops at this time and waits to see the pollen on its way (NaN: not known yet), once per pollen. */
    private double stopAheadT = Double.NaN;
    /** Expected touch of the pollen that was let go. */
    private double touchT = Double.NaN;
    /** This early stop is a stop ahead, not a likely touch. */
    private boolean aheadStop = false;
    private double sumLeadMs = 0;
    private int nLead = 0;
    private double[] lastWaitMs = nan(), lastAims = nan();
    /** This run's reports per pollen: IN / LOW / HIGH counts (the per-pollen counter). */
    private final int[] inN = new int[N], lowN = new int[N], highN = new int[N];
    private int[] countedCodes = null;
    private PollenLog pollenLog = null;

    // ---- score + status
    private int lastIn = -1, lastReported = 0, perfectStreak = 0, bestStreak = 0;
    private String lastAction = "Spin up (A), hold right trigger: a burst";
    /** IN per burst the battery costs now (full power can't reach the best start speed). */
    private double batteryCostIn = 0;
    /** Warn the driver from this much. */
    private static final double BATTERY_WARN_IN = 0.15;

    public BurstController() {
        window.load();
        distance.load();
        windowChanged();
    }

    /** The A window was loaded or taught: is there one, and pollen 1's best speed from it. */
    private void windowChanged() {
        aKnown = window.known("A");
        freeStart = aKnown ? planFor("A", SHOOTER_MAX_RPM, SHOOTER_MAX_RPM).start : Double.NaN;
        planT = -10;                                         // re-plan now
    }

    /**
     * Where the robot stands: inches from its centre to the cell's opening, and degrees off the way
     * the opening faces (NaN, NaN: unknown). Call every loop before update().
     */
    public void setSpot(double range, double bearing) {
        this.range = range;
        this.bearing = bearing;
    }

    /** The aims follow the distance now. */
    public boolean followsDistance() {
        return SHOT_SPEED_BY_DISTANCE && perPollen() && aKnown && tagFor(liveTarget).equals("A")
                && !Double.isNaN(range + bearing);
    }

    /** Rpm added to every pollen's aim for the distance (0: at the wall, or not following it). */
    public double getDistanceRpm() {
        return followsDistance() ? distance.rpm(range, bearing) : 0;
    }

    /** How far pollen 1's best speed here is above what the flywheel reaches on this battery (rpm, 0: it does). */
    public double getShortRpm() {
        if (topRpm <= 0 || Double.isNaN(freeStart)) return 0;
        return Math.max(0, freeStart + getDistanceRpm() + POLLEN_TRIM_RPM[0] - startBatteryTrim()
                - Math.min(reachStart(), SHOOTER_MAX_RPM));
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
                && ((!released && hits >= 1 && hits < N) || !Double.isNaN(earlyStopT));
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
        if (supplyRuns && now - ranT < 0.2) ranS += now - ranT;
        ranT = now;
        ranBefore.addLast(new double[]{now, ranS});
        while (ranBefore.size() > 2 && ranBefore.peekFirst()[0] < now - 0.35) ranBefore.pollFirst();
        double u = plan(now, shooterOn, target, rpm, power, voltage, model, feeding, held);
        supplyRuns = feeding && !holdSupply();
        return u;
    }

    /** How far the supply had run at that time (s of running). */
    private double ranAt(double t) {
        double[] a = ranBefore.peekFirst();
        for (double[] b : ranBefore) {
            if (b[0] >= t) return b[0] <= a[0] ? b[1] : a[1] + (t - a[0]) / (b[0] - a[0]) * (b[1] - a[1]);
            a = b;
        }
        return a[1];
    }

    /** Supply running until pollen k touches the roller (s), from standing still. */
    private double leadS(int k) {
        if (!POLLEN_STOP_AHEAD) return POLLEN_LEAD_S[Math.min(k, POLLEN_LEAD_S.length - 1)];
        return Math.max(0.01, POLLEN_TRAVEL_S[k] - (ranS - ranAtTouch)) + SUPPLY_RESTART_S;
    }

    /** The flywheel's speed when the held pollen touches it, if the supply starts now: full power up to its aim, then held there. */
    private double speedOnArrival(double now, double aim, double rpm, double voltage, FlywheelModel model) {
        double lead = leadS(hits);
        if (now - lastHit < POLLEN_DROP_S && !Double.isNaN(exits[hits - 1])) {
            // The reading still falls: count from the speed before the hit, less what a pollen takes.
            double since = Math.max(0, now - (lastHit - POLLEN_SEEN_S) - POLLEN_CONTACT_S);
            return Math.min(aim, model.predict(exits[hits - 1] - adjust.getTakes(), 1, since + lead, voltage) - adjust.getExtra(hits));
        }
        if (rpm >= aim - 15) return model.predict(rpm, hold(model, aim, rpm, voltage), lead, voltage);
        return Math.min(aim, model.predict(rpm, 1, lead + SHOT_SENSOR_LAG, voltage) - adjust.getExtra(hits));
    }

    private double plan(double now, boolean shooterOn, double target, double rpm, double power,
                        double voltage, FlywheelModel saved, boolean feeding, boolean held) {
        FlywheelModel model = adjust.real(saved);
        if (feeding) lastFeedTime = now;
        rpmNow = rpm;
        // Battery for the start speed: smoothed (~1 s) and only between bursts, so a burst's sag
        // doesn't move it and the start is fixed once the supply starts.
        if (!feeding && voltage > 7) startVolts = startVolts <= 0 ? voltage : 0.9 * startVolts + 0.1 * voltage;
        currentAim = Double.NaN;
        if (held && !wasHeld) triggerT = now;                  // trigger pressed (shooter on)
        wasHeld = held;
        if (!shooterOn) {
            // Off: forget "ready" and "steady", or a restart with the trigger held would start the
            // supply at once on the old readiness (PR #1 review).
            readySince = steadySince = -1;
            fullPower = false;
            burstActive = false;
            wasFeeding = false;
            hits = 0;
            detector.reset();
            liveBurstNo = 0;
            return Double.NaN;
        }

        // A burst starts when the supply starts feeding.
        if (feeding && !wasFeeding && !burstActive) {
            burstActive = true;
            feedStart = now;
            ranAtTouch = ranS;                               // pollen 1: counted from the supply's start
            lastBurstS = Double.NaN;
            lastBurstHits = 0;
            hits = 0;
            Arrays.fill(exits, Double.NaN);
            Arrays.fill(gapMs, Double.NaN);
            liveBurstNo = bursts + 1;
            lastExitRpm = Double.NaN;
            readySince = steadySince = -1;
            burstRange = followsDistance() ? range : Double.NaN;
            burstBearing = followsDistance() ? bearing : Double.NaN;
            burstDistanceRpm = getDistanceRpm();
            startAim = startRpm(target);
            for (int k = 0; k < N; k++) aims[k] = perPollen() ? pollenAim(k, target)
                    : plan != null ? startAim - window.offset(k) : Double.NaN;
            aims[0] = startAim;
            released = true;
            rightSpeed = false;
            holdSince = Double.NaN;
            Arrays.fill(waitMs, Double.NaN);
            Arrays.fill(releaseT, Double.NaN);
            Arrays.fill(leadMs, Double.NaN);
            Arrays.fill(earlyMs, Double.NaN);
            earlyStopT = stopAheadT = Double.NaN;
            aheadStop = false;
        }
        wasFeeding = feeding;

        detector.expect(adjust.getTakes() / POLLEN_TAKES_RPM, !burstActive || !AUTO_ADJUST || hits < 1 || hits >= N
                || ranS - ranAtTouch > 0.5 * POLLEN_TRAVEL_RUN_S[hits]);
        boolean newHit = detector.update(now, rpm, power, voltage, model,
                now - lastFeedTime < SHOT_FEED_WINDOW) > 0;
        if (burstActive && newHit) learnTook = true;          // only pollen of a burst: slowing down can look like a hit
        if (!Double.isNaN(detector.getTook())) {
            if (learnTook) adjust.pollenTook(detector.getTook());
            learnTook = false;
        }
        double[] seen = detector.powerSeen(now);
        adjust.wheel(now, !feeding && !burstActive && !detector.isInContact() && now - lastHit > 0.2 && now - lastFeedTime > 0.2,
                rpm, seen[1], seen[2], model);
        // Per-pollen: the pollen being shot (1-3) likely touches the roller - stop the supply now so
        // the next one stays back; its sure hit comes ~20 ms later and the hold goes on from there.
        boolean early = perPollen() && POLLEN_EARLY_STOP && burstActive && released && hits <= N - 2;
        // Before pollen 1 can be there, a dip is only the supply's own start pulling the battery down.
        boolean tooSoon = hits == 0 && ranS - ranAtTouch < POLLEN_TRAVEL_RUN_S[0] - POLLEN_FIRST_EARLY_S;
        if (early && !tooSoon && Double.isNaN(earlyStopT) && detector.isTouchLikely()) earlyStopT = now;
        if (burstActive && newHit) {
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
                lastExitRpm = exits[hits];
                // let go because its speed was right (not after the longest wait): did it get that speed?
                if (rightSpeed) adjust.left(hits, aims[hits], exits[hits]);
            }
            rightSpeed = false;
            hits++;
            lastHit = now;
            ranAtTouch = ranAt(now - POLLEN_SEEN_S);
            lastBurstS = now - triggerT;
            lastBurstHits = hits;
            if (hits < N) {                                  // per-pollen: hold the next one
                released = false;
                holdSince = now;
            }
        }

        // The pollen on its way has touched by now, and the next one sits close behind it: the supply waits until the hit is
        // seen, or the next one would follow into a slow flywheel. Not seen: the supply runs on (a gap, a jam, no ball).
        if (POLLEN_STOP_AHEAD && perPollen() && burstActive && released && hits <= N - 2 && Double.isNaN(earlyStopT)) {
            if (Double.isNaN(stopAheadT)) {
                stopAheadT = (hits == 0 ? now - (ranS - ranAtTouch) + POLLEN_TRAVEL_RUN_S[0] : touchT) + POLLEN_TRAVEL_RUN_S[hits + 1] - POLLEN_STOP_MARGIN_S;
            }
            if (now >= stopAheadT) {
                earlyStopT = now;
                aheadStop = true;
                stopAheadT = Double.POSITIVE_INFINITY;
            }
        }

        // A likely touch with no sure hit after POLLEN_STOP_CONFIRM_S: not a pollen, run on.
        if (!Double.isNaN(earlyStopT) && (!burstActive || now - earlyStopT > (aheadStop ? POLLEN_AHEAD_WAIT_S : POLLEN_STOP_CONFIRM_S))) {
            if (burstActive && !aheadStop) {
                earlyFalse++;
                if (hits == 0) stopAheadT = Double.NaN;      // it stood: count on from what the supply really ran
            }
            earlyStopT = Double.NaN;
            aheadStop = false;
        }

        // Per-pollen: let the held pollen go once the flywheel will be at its aim on arrival.
        if (perPollen() && burstActive && !released && hits >= 1 && hits < N) {
            double aim = aims[hits];
            double at = speedOnArrival(now, aim, rpm, voltage, model);
            boolean settled = now - lastHit >= POLLEN_DROP_S;
            rightSpeed = at >= aim - POLLEN_TOL_RPM && at <= aim + POLLEN_OVER_RPM;
            if (rightSpeed || settled && (now - holdSince >= POLLEN_WAIT_MAX_S || stuckBelow(aim))) {
                released = true;
                waitMs[hits] = 1000 * (now - holdSince);
                releaseT[hits] = now;
                touchT = now + leadS(hits);
                stopAheadT = Double.NaN;
                aheadStop = false;
            }
        }

        // Burst over: all pollen out, or trigger released.
        if (burstActive && (hits >= BALLS_PER_BURST || !held)) {
            burstActive = false;
            finishBurst(target);
        }
        if (!burstActive && !feeding) liveBurstNo = 0;

        // Start speed for the next burst (re-planned between bursts only).
        if (target != liveTarget) readySince = steadySince = -1;   // a new target: measure readiness again
        liveTarget = target;
        double top = model.steadyRpm(1.0, voltage);                    // full-power speed now
        topRpm = topRpm <= 0 ? top : 0.9 * topRpm + 0.1 * top;
        tau = model.tau();
        // Again at once when the battery recovers (the robot stops driving): the flywheel then gets its new speed in time.
        if (!burstActive && (now - planT > 0.25 || !tagFor(target).equals(planTag) || Math.abs(topRpm - planTop) > PLAN_AGAIN_RPM)) {
            planTop = topRpm;
            planTag = tagFor(target);
            plan = !MODEL_CONTROL ? null
                    // the window counts in the wall's rpm, so the flywheel's limits do too
                    : perPollen() ? planFor(planTag, reachStart() - getDistanceRpm(), reach() - getDistanceRpm())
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
            return Double.NaN;
        }
        // Steady: the measured speed has not moved one speed step (43 rpm) since steadySince.
        if (steadySince < 0 || Math.abs(rpm - steadyRpm) > 45) {
            steadySince = now;
            steadyRpm = rpm;
        }
        fullPower = false;
        if (!burstActive && !feeding) {                     // spin-up: full power to the start speed, then hold it
            currentAim = startRpm(target);
            if (Math.abs(rpm - currentAim) > BURST_READY_TOL_RPM) readySince = -1;
            else if (readySince < 0) readySince = now;
            fullPower = rpm < currentAim - 15;
            return fullPower ? 1.0 : hold(model, currentAim, rpm, voltage);
        }
        if (!burstActive || !feeding || hits >= BALLS_PER_BURST) return Double.NaN;
        currentAim = startAim;
        if (hits == 0) {
            // Pollen 1 starts squeezing ~0.1 s before it is detected, and every bit of speed it
            // lacks is missing for pollen 2-4 too: FULL power up to the start speed, then hold it.
            return rpm < startAim - 15 ? 1.0 : hold(model, startAim, rpm, voltage);
        }
        if (perPollen()) {
            // Each pollen its own aim: full power up to it, then hold it (above it: let it coast).
            currentAim = aims[Math.min(hits, N - 1)];
            fullPower = rpm < currentAim - 15;
            return fullPower ? 1.0 : hold(model, currentAim, rpm, voltage);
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

    /** Every pollen's own speed for a burst with this battery (ShotWindow.planPerPollen), in the wall's rpm. */
    private ShotWindow.Plan planFor(String tag, double maxStart, double maxRest) {
        return window.planPerPollen(tag, maxStart, maxRest, (topRpm > 0 ? topRpm : 5000) - getDistanceRpm(), tau);
    }

    /** The most pollen 1 (the start speed) may aim for, BURST_START_HEADROOM_RPM below full power. */
    private double reachStart() {
        return topRpm > 0 ? topRpm - BURST_START_HEADROOM_RPM : SHOOTER_MAX_RPM;
    }

    private double startRpm(double target) {
        double max = MODEL_CONTROL ? reachStart() : SHOOTER_MAX_RPM;
        if (perPollen()) return pollenAim(0, target);
        return Range.clip((plan != null ? plan.start : target + BURST_START_BOOST_RPM) - startBatteryTrim(),
                0, Math.min(max, SHOOTER_MAX_RPM));
    }

    /** Per-pollen: the most pollen 2-4 may aim for, POLLEN_HEADROOM_RPM below full power now. */
    private double reach() {
        return topRpm > 0 ? topRpm - POLLEN_HEADROOM_RPM : SHOOTER_MAX_RPM;
    }

    /**
     * Per-pollen aim of pollen k: the window's best speed for it (no window yet: the A / Y speed),
     * plus its trim and the distance's, minus the high-battery trim; at most what the flywheel can reach.
     */
    private double pollenAim(int k, double target) {
        double base = plan != null ? plan.speeds[k] : target;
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

    private void finishBurst(double target) {
        int got = Math.min(hits, N);
        if (got < 1) {
            lastAction = "No pollen detected";
            return;
        }
        bursts++;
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
                        adjust.getTakes(), adjust.getStrength(), adjust.getExtra(k));
            }
        }
        // Fewer than 4 counted: two pollen close together may have looked like one hit (then the
        // later speeds belong to the wrong pollen), or fewer were loaded: learn pollen 1 only.
        lastUnsure = got < N;
        if (lastUnsure) for (int k = 1; k < N; k++) lastExits[k] = Double.NaN;
        lastGapMs = gapMs.clone();
        lastTarget = target;
        lastRange = burstRange;
        lastBearing = burstBearing;
        lastDistanceRpm = burstDistanceRpm;
        lastTag = planTag;                                   // planTag is fixed while a burst runs
        lastAction = got + " pollen in " + getLastBurstInfo() + (lastUnsure ? " (count unsure: only pollen 1 is learned)" : "")
                + " - report them on gamepad 2 (RB = submit)";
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
            perfectStreak = reported == N && in == N ? perfectStreak + 1 : 0;
            bestStreak = Math.max(bestStreak, perfectStreak);
        } else if (countedCodes != null) {
            count(countedCodes, -1);                         // a re-report replaces the counts
        }
        count(codes, +1);
        countedCodes = codes.clone();
        if (pollenLog != null) pollenLog.report(now(), bursts, st);

        String tag = lastTag != null ? lastTag : tagFor(lastTarget);
        if (learnedBurst == bursts) undoLearned();           // replaces this burst's earlier report
        learnedBurst = bursts;
        learnedDistance = !Double.isNaN(lastRange) && !DistanceSpeed.atWall(lastRange, lastBearing);
        if (learnedDistance) {
            // Shot from somewhere else: this distance learns, the wall's tuned window stays as it is.
            double change = distance.learn(lastRange, codes);
            distance.save();
            lastAction = String.format(Locale.US, "Report %d/%d IN learned for %.0f in: %+.0f rpm there (wall speeds unchanged)",
                    in, reported, lastRange, change);
            return;
        }
        double[] wallExits = lastExits.clone();              // the window counts in the wall's rpm
        for (int k = 0; k < N; k++) wallExits[k] -= lastDistanceRpm;
        window.learn(tag, codes, wallExits);
        window.save();
        windowChanged();
        ShotWindow.Plan p = perPollen() ? planFor(tag, reachStart(), reach()) : window.plan(tag, reachStart() + 30);
        lastAction = p == null
                ? String.format(Locale.US, "Report %d/%d IN learned - window %s needs an IN first", in, reported, tag)
                : perPollen()
                ? String.format(Locale.US, "Report %d/%d IN learned%s. Window %.0f-%.0f -> next aims %.0f %.0f %.0f %.0f (+trims), expect %.1f IN",
                        in, reported, lastUnsure ? " (pollen 1 only: count unsure)" : "", p.lo, p.hi,
                        p.speeds[0], p.speeds[1], p.speeds[2], p.speeds[3], p.expectedIn)
                : String.format(Locale.US, "Report %d/%d IN learned%s. Window %.0f-%.0f -> next start %.0f, expect %.1f IN",
                        in, reported, lastUnsure ? " (pollen 1 only: count unsure)" : "", p.lo, p.hi, p.start, p.expectedIn);
    }

    /** Per-pollen counter: adds (+1) or takes back (-1) one report's IN / LOW / HIGH per pollen. */
    private void count(int[] codes, int d) {
        for (int k = 0; k < N; k++) {
            if (codes[k] == ShotWindow.IN) inN[k] += d;
            else if (codes[k] == ShotWindow.LOW) lowN[k] += d;
            else if (codes[k] == ShotWindow.HIGH) highN[k] += d;
        }
    }

    /** Undoes the last learned report. */
    public void undoReport() {
        if (learnedBurst < 0) {
            lastAction = "Nothing to undo";
            return;
        }
        if (countedCodes != null && scoredBurst == learnedBurst) {
            count(countedCodes, -1);
            countedCodes = null;
        }
        if (pollenLog != null) pollenLog.undo(now(), learnedBurst);
        undoLearned();
        learnedBurst = -1;
        lastAction = "Undid the last report";
    }

    private void undoLearned() {
        if (learnedDistance) {
            distance.undoLast();
            distance.save();
        } else {
            window.undoLast();
            window.save();
        }
        windowChanged();
    }

    /** Gamepad 1 A (far = false) or Y (far = true) was pressed: plan from and learn into that window. */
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
    /** Burst number for the log while its supply is still running, else 0. */
    public int getLogBurst() { return liveBurstNo; }
    /** RPM right before the last pollen hit (its exit speed). */
    public double getLastExit() { return lastExitRpm; }
    /** ms between the last detected pollen and the one before it (pollen 1: since the supply started). */
    public double getLastHitGapMs() { return lastHitGapMs; }
    /** The last burst's planned speed per pollen (rpm, as the robot sees it; NaN without a window). */
    public double[] getAims() { return aims.clone(); }
    /** The last finished burst: ms the supply held each pollen (NaN: not held / pollen 1). */
    public double[] getLastWaitMs() { return lastWaitMs.clone(); }
    /** Planned speed for the next pollen, NaN when not planning. */
    public double getCurrentAim() { return currentAim; }

    private double previewRpm = Double.NaN;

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
