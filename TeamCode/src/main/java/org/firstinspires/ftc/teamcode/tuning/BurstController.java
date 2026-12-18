package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.control.FlywheelModel;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.Arrays;
import java.util.Locale;
import java.util.function.DoubleSupplier;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * One burst of 4 pollen, and the gamepad 2 reports that teach it.
 *
 * AIMED BURST (BURST_AIMED, the default with MODEL_CONTROL; see RobotConstants): every pollen has
 * an aim speed (pollen 1: the start speed, planned with pollen 2; pollen 3 / 4: the scoring
 * window's best speed for that pollen). Pollen 1 at most BURST_START_HEADROOM_RPM below the
 * full-power speed, pollen 3 / 4 at most BURST_HEADROOM_RPM below it.
 *   spin-up       the flywheel goes to the start speed; startReady() lets the supply start once
 *                 it holds it
 *   pollen 1      held at the start speed
 *   pollen 2      full power (it comes ~80 ms after pollen 1 whatever the supply does)
 *   pollen 3 / 4  holdLastPollen(): the supply waits until the flywheel model says the flywheel
 *                 will be at the pollen's aim when it gets there; full power, never above the aim.
 *                 Pollen 3 late: one more short push. Not seen at all: on to pollen 4.
 *   counting      pollen 3 / 4 count only once the supply restarted for them; an earlier hit is
 *                 a pollen counted twice (or pollen 3 pressed against pollen 2: then the burst
 *                 teaches only pollen 1, its count may be one behind). A burst that ends with
 *                 fewer than 4 counted teaches only pollen 1 too (pollen 3 right behind pollen 2
 *                 can look like one hit: then pollen 4 was counted as pollen 3).
 *
 * 17 Dec burst (BURST_AIMED off):
 *   spin-up wait  fixed BURST_SPINUP_DELAY; the flywheel goes to the START SPEED: the scoring
 *                 window's plan (ShotWindow), or target + BURST_START_BOOST_RPM while this preset
 *                 has no IN reported yet; lowered on a high battery (startBatteryTrim)
 *   pollen 1      full power up to the start speed, then held there
 *   pollen 2-4    with a window: FULL power (the plan already counts on each one leaving slower
 *                 than the one before). No window yet: the power that brings the flywheel back to
 *                 the target BURST_GAP_S after the last pollen. While waiting for a late pollen the
 *                 flywheel never goes above LATE_CAP_RPM.
 *   supply waits  holdLastPollen(): short stops before pollen 3 and 4 so the flywheel climbs back
 *                 up (the pollen 4 wait is longer on a weak battery).
 * Hits and each pollen's speed come from the PollenDetector.
 *
 * LEARNING: only a gamepad 2 report (applyReport) changes anything: the reported pollen go into
 * the scoring window (edges + burst shape), which plans the next start speed. A burst on its own
 * changes nothing. A second report of the same burst replaces the first; undoReport takes it back.
 */
public class BurstController {

    private static final int N = 4;
    /** If the third hit never shows (two pollen counted as one), the supply restarts after this. */
    private static final double LAST_PAUSE_GIVE_UP_S = 0.25;
    /** Aimed burst: a pollen's drop is over this long after its hit is detected. */
    private static final double DROP_DONE_S = 0.04;
    /** Aimed burst: a pollen not detected this long after it was due counts as gone. */
    private static final double HIT_MISSING_S = 0.25;

    /** PC simulation only: its own time source (null on the robot = the real clock). */
    public static DoubleSupplier simClock = null;
    private final ElapsedTime clock = new ElapsedTime();
    private double now() { return simClock != null ? simClock.getAsDouble() : clock.seconds(); }

    private final PollenDetector detector = new PollenDetector();
    private final ShotWindow window = new ShotWindow();
    private ShotWindow.Plan plan = null;
    private String planTag = "A";
    private double planT = -10, topRpm = 0, liveTarget = 0;

    // ---- battery: start-speed trim and the pollen 4 wait
    private double startVolts = 0, waitVolts = 0, waitRpm = 0;
    private FlywheelModel waitModel = null;
    private String lastWaitInfo = "";

    // ---- the burst in progress
    private boolean burstActive = false, wasFeeding = false;
    private double feedStart, lastHit = -100, lastFeedTime = -100;
    private int hits = 0, liveBurstNo = 0, cappedPollen = -1, doubleCounts = 0;
    private final double[] hitTime = new double[N], exits = nan(), gapMs = nan();
    private double lastExitRpm = Double.NaN, lastHitGapMs = Double.NaN, currentAim = Double.NaN;
    private double eachWaitS = -1, lastWaitS = -1;          // this burst's waits; -1 = not yet

    // ---- aimed burst: readiness and this burst's aims and supply restarts (NaN = not yet)
    private double readySince = -1, steadySince = -1, steadyRpm = 0;
    private boolean p2Assumed = false;                      // pollen 2 counted without its own hit
    private double p3DoneT = Double.NaN;                    // pollen 3 out (or given up)
    private boolean pushedAgain = false;                    // pollen 3 needed a second push
    /** This burst's count may be off (pollen 3 came with pollen 2, or pollen 3 never seen);
     *  a burst that ends with fewer than 4 counted is unsure too (finishBurst). */
    private boolean unsure = false, lastUnsure = false, lastAimed = false, lastNonstop = false, lastFast = false;
    // ---- burst time: trigger -> pollen 4's hit (seen), for the driver (fast burst goal: 0.4 s)
    private boolean wasHeld = false;
    private double triggerT = Double.NaN, lastBurstS = Double.NaN;
    private int lastBurstHits = 0;
    // ---- nonstop feed: the supply runs slow from pollen 1's hit until the trigger is released
    private boolean slowFeed = false;
    private final double[] aims = nan();
    private double release3T = Double.NaN, release4T = Double.NaN;

    // ---- the last finished burst (what a report is about)
    private int bursts = 0, learnedBurst = -1, scoredBurst = -1;
    private double[] lastExits = nan(), lastGapMs = nan();
    private double lastTarget = 0;

    // ---- score + status
    private int lastIn = -1, lastReported = 0, perfectStreak = 0, bestStreak = 0;
    private String lastAction = "Spin up (A), hold right trigger: a burst";

    public BurstController() {
        window.load();
    }

    // ================================================================ supply waits

    private static boolean aimed() {
        return MODEL_CONTROL && BURST_AIMED && !BURST_NONSTOP && !BURST_FAST && BALLS_PER_BURST == N;
    }

    /**
     * No supply stops: FTC 16010's nonstop feed (RobotConstants.BURST_NONSTOP, slow after pollen 1)
     * or the fast burst (RobotConstants.BURST_FAST, full speed).
     */
    private static boolean nonstop() {
        return MODEL_CONTROL && (BURST_NONSTOP || BURST_FAST) && BALLS_PER_BURST == N;
    }

    /** The fast burst (RobotConstants.BURST_FAST): no spin-up wait, supply and flywheel at full power. */
    public static boolean fast() {
        return MODEL_CONTROL && BURST_FAST && BALLS_PER_BURST == N;
    }

    /**
     * Gamepad 1 dpad right (TeleOp, Shooter Test): aimed burst -> nonstop feed -> fast burst ->
     * aimed burst. Only one of BURST_NONSTOP / BURST_FAST is ever on. Not while shooting.
     */
    public static void cycleBurstMode() {
        if (BURST_FAST) { BURST_FAST = false; BURST_NONSTOP = false; }
        else if (BURST_NONSTOP) { BURST_NONSTOP = false; BURST_FAST = true; }
        else BURST_NONSTOP = true;
    }

    /** Fast burst: the supply runs at full power (no battery slow-down, FAST_SUPPLY_FULL_POWER). */
    public boolean supplyFullPower() {
        return fast() && FAST_SUPPLY_FULL_POWER;
    }

    /** Nonstop feed: no pollen 1 hit this long after the supply started (147 ms on 17 Dec): slow anyway. */
    private static final double NONSTOP_SLOW_BY_S = 0.35;

    /** Supply speed for this loop (x full feed speed): the nonstop feed slows from pollen 1's hit. */
    public double supplySpeed() {
        return slowFeed ? SUPPLY_NONSTOP_SLOW : 1.0;
    }

    /**
     * Nonstop feed: every pollen's speed = the aimed burst's pollen 1 start speed (the scoring
     * window's, at most BURST_START_HEADROOM_RPM below full power). Not the A speed: 17 Dec
     * reports, pollen 1 at 4971 rpm and more went HIGH 21 of 28 times (A = 5000).
     */
    private double nonstopAim(double target) {
        if (fast()) return topRpm > 0 ? Math.min(target, topRpm - FAST_START_HEADROOM_RPM) : target;
        return startRpm(target);
    }

    /** Fast burst: the flywheel is close enough to its start speed for the supply to start now. */
    public boolean fastReady() {
        return fast() && liveTarget > 0 && waitRpm >= nonstopAim(liveTarget) - FAST_GO_TOL_RPM;
    }

    /** Last burst: trigger -> the last pollen seen (~0.05 s after it touched the flywheel), s. NaN: none seen. */
    public double getLastBurstS() { return lastBurstS; }

    /** Last burst's time for the driver: "0.36 s to pollen 4" (trigger -> the last pollen seen). */
    public String getLastBurstInfo() {
        return Double.isNaN(lastBurstS) ? "-" : String.format(Locale.US, "%.2f s to pollen %d", lastBurstS, lastBurstHits);
    }

    /** Aimed burst: IN per burst the battery costs now (full power can't reach the best aims). */
    private double batteryCostIn = 0;
    /** Warn the driver from this much (12.5 V on 18 Dec: the window's plan lost ~0.2). */
    private static final double BATTERY_WARN_IN = 0.15;

    /**
     * Spin-up: may the supply start, this long after the trigger was pressed? Aimed burst: once
     * the flywheel has held the start speed (within BURST_READY_TOL_RPM) for BURST_READY_SETTLE_S,
     * or has stayed steady (one speed step) for STEADY_S within STEADY_TOL_RPM of it (a flywheel
     * model that is a bit off holds a little beside the aim), or has stopped climbing at full
     * power for STUCK_S (it can't get there: roller rubbing, weak battery - waiting won't help;
     * 18 Dec logs: full power reached only 3500-4000 rpm for a minute), at the latest after
     * BURST_READY_MAX_S. Otherwise after the fixed BURST_SPINUP_DELAY.
     */
    public boolean startReady(double sinceTrigger) {
        if (fast()) return sinceTrigger >= BURST_READY_MAX_S || fastReady() || stuckBelow(nonstopAim(liveTarget));
        if (!aimed() && !nonstop()) return sinceTrigger >= BURST_SPINUP_DELAY;
        double now = now(), steady = steadySince >= 0 ? now - steadySince : 0;
        return sinceTrigger >= BURST_READY_MAX_S
                || (readySince >= 0 && now - readySince >= BURST_READY_SETTLE_S)
                || (steady >= STEADY_S && Math.abs(waitRpm - currentAim) <= STEADY_TOL_RPM)
                || stuckBelow(currentAim);
    }
    private static final double STEADY_S = 0.15, STEADY_TOL_RPM = 150, STUCK_S = 0.25;
    /** Last power planned was full power (aimed burst: climbing to an aim). */
    private boolean fullPower = false;
    /** Last time the flywheel stopped climbing below its aim at full power, and by how much. */
    private double stuckT = -100, stuckShortRpm = 0;

    /**
     * True when the flywheel has stopped climbing at full power below `aim` (STUCK_S without
     * moving one speed step): it can't get there now (roller rubbing, weak battery, flywheel
     * model out of date), so waiting longer won't help. Remembered for the driver's warning.
     */
    private boolean stuckBelow(double aim) {
        double now = now();
        if (!fullPower || steadySince < 0 || now - steadySince < STUCK_S || Double.isNaN(aim) || waitRpm >= aim - 15) return false;
        stuckT = now;
        stuckShortRpm = aim - waitRpm;
        return true;
    }

    /** Spin-up line for the driver: what the supply is waiting for. */
    public String spinUpStatus(double sinceTrigger) {
        if (!aimed() && !nonstop()) return String.format(Locale.US, "spin-up wait %.1f s", Math.max(0, BURST_SPINUP_DELAY - sinceTrigger));
        return String.format(Locale.US, "spin-up: %.0f -> start %.0f rpm%s", waitRpm, currentAim,
                readySince >= 0 ? " (holding)" : "");
    }

    /**
     * True while the supply should stop. Call before setting the supply.
     *
     * Pollen 3: BURST_EACH_PAUSE_S, starting BURST_LAST_PAUSE_DELAY_S after pollen 1's hit (pollen 2
     * is already on its way, pollen 3 still in the supply).
     * Pollen 4: from BURST_LAST_PAUSE_DELAY_S after pollen 2's hit (about when pollen 3 reaches the
     * wheel; pollen 4 sits further back by the pollen 3 wait, so it starts that much later) until
     * the battery-scaled BURST_LAST_PAUSE_S after pollen 3's hit. If pollen 3's hit never shows (two
     * pollen counted as one), the supply restarts LAST_PAUSE_GIVE_UP_S after pollen 2's hit.
     * 17 Dec 2026: stopping at pollen 3's hit was too LATE (pollen 4 was already pressed against it);
     * at pollen 2's hit too EARLY (pollen 4, with nothing behind it, stuck in the supply 2 of 3 times).
     */
    public boolean holdLastPollen() {
        if (!burstActive || BALLS_PER_BURST != N || nonstop()) return false;
        if (aimed()) return aimedHold();
        double now = now(), d = BURST_LAST_PAUSE_DELAY_S;
        if (BURST_EACH_PAUSE_S > 0 && hits >= 1 && hits <= 2) {
            double since1 = now - hitTime[0];
            if (since1 >= d && eachWaitS < 0) eachWaitS = BURST_EACH_PAUSE_S;
            if (since1 >= d && since1 < d + eachWaitS) return true;
        }
        if (BURST_LAST_PAUSE_S <= 0) return false;
        double each = Math.max(0, eachWaitS), since = now - lastHit;
        if (hits == N - 2) return since >= d + each && since < LAST_PAUSE_GIVE_UP_S + each;
        if (hits == N - 1) {
            if (lastWaitS < 0) lastWaitS = batteryWait(BURST_LAST_PAUSE_S);
            return since < lastWaitS;
        }
        return false;
    }

    /**
     * Aimed burst: true while the supply waits for the flywheel (RobotConstants.BURST_AIMED).
     * Pollen 3: stopped from BURST_LAST_PAUSE_DELAY_S after pollen 1's hit until pollen 2's drop
     * is over and the flywheel will be at aims[2] FEED_LEAD3_S after the restart. The supply then
     * runs BURST_STOP2_AFTER_S (pollen 3 into the push wheel, pollen 4 not yet) and stops again.
     * Pollen 3 not seen BURST_P3_PUSH_AGAIN_S after the restart: one more push of BURST_P3_PUSH_S.
     * Pollen 4: once pollen 3's drop is over (or pollen 3 was not seen in BURST_P3_MISSING_S), the
     * supply restarts when the flywheel will be at aims[3] FEED_LEAD4_S later, and runs on.
     * Time based, so a pollen counted twice can't restart the supply early.
     */
    private boolean aimedHold() {
        if (hits < 1) return false;                                   // pollen 1 on its way
        double now = now(), since1 = now - hitTime[0];
        if (since1 < BURST_LAST_PAUSE_DELAY_S) return false;          // pollen 2 still pushed in
        if (Double.isNaN(release3T)) {
            boolean p2Done = hits >= 2 ? p2Assumed || now - hitTime[1] >= DROP_DONE_S : since1 >= HIT_MISSING_S;
            if (since1 < BURST_RELEASE_MAX_S && !(p2Done && (reaches(aims[2], FEED_LEAD3_S) || stuckBelow(aims[2])))) return true;
            release3T = now;
            return false;
        }
        double since3 = now - release3T;
        if (since3 < BURST_STOP2_AFTER_S) return false;               // pollen 3 into the push wheel
        if (!Double.isNaN(release4T)) return false;                   // pollen 4 on its way
        if (Double.isNaN(p3DoneT)) {
            if (hits >= 3) {
                if (now - hitTime[2] < DROP_DONE_S) return true;
                p3DoneT = now;
            } else if (since3 < BURST_P3_MISSING_S) {
                // not seen yet: one more short push (the restart may have stopped just short of it)
                if (since3 >= BURST_P3_PUSH_AGAIN_S && since3 < BURST_P3_PUSH_AGAIN_S + BURST_P3_PUSH_S) {
                    pushedAgain = true;
                    return false;
                }
                return true;
            } else {
                p3DoneT = now;                                        // never seen: count unsure
                unsure = true;
            }
        }
        if (now - p3DoneT < BURST_RELEASE_MAX_S && !(reaches(aims[3], FEED_LEAD4_S) || stuckBelow(aims[3]))) return true;
        release4T = now;
        lastWaitInfo = String.format(Locale.US, "pollen 3 restart %.0f ms after pollen 1, pollen 4 restart %.0f ms after that%s",
                1000 * (release3T - hitTime[0]), 1000 * (release4T - release3T), pushedAgain ? " (pollen 3 pushed twice)" : "");
        return false;
    }

    /** Will the flywheel be at `aim` (as the robot sees it) in `lead` s at full power? */
    private boolean reaches(double aim, double lead) {
        return waitModel == null || Double.isNaN(aim)
                || waitModel.predict(waitRpm, 1.0, lead, waitVolts) >= aim;
    }

    /**
     * Battery-dynamic wait: baseS is the wait on a BATTERY_BASE_V battery. On this battery the
     * flywheel recovers slower (or faster), so the wait becomes the time it takes HERE to reach the
     * speed a BATTERY_BASE_V battery reaches in baseS - from the speed now, flywheel model at full
     * power. At most BATTERY_WAIT_MAX x baseS.
     */
    private double batteryWait(double baseS) {
        if (BATTERY_BASE_V <= 0 || waitModel == null || waitVolts < 7 || waitRpm <= 0) return baseS;
        double tau = waitModel.tau();
        double wBase = waitModel.steadyRpm(1.0, BATTERY_BASE_V);   // full-power speed, base battery
        double wHere = waitModel.steadyRpm(1.0, waitVolts);        // full-power speed, this battery
        double aim = wBase - (wBase - waitRpm) * Math.exp(-baseS / tau);
        double max = baseS * BATTERY_WAIT_MAX;
        if (wHere - aim < 30 || wHere <= waitRpm) return max;      // can't get there: longest wait
        double t = Math.min(max, Math.max(0, tau * Math.log((wHere - waitRpm) / (wHere - aim))));
        lastWaitInfo = String.format(Locale.US, "%.0f ms (base %.0f ms @ %.1f V, now %.2f V)",
                1000 * t, 1000 * baseS, BATTERY_BASE_V, waitVolts);
        return t;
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
        if (feeding) lastFeedTime = now;
        waitRpm = rpm;
        waitVolts = voltage;
        waitModel = model;
        // Battery for the start speed: smoothed (~1 s) and only between bursts, so a burst's sag
        // doesn't move it and the start is fixed once the supply starts.
        if (!feeding && voltage > 7) startVolts = startVolts <= 0 ? voltage : 0.9 * startVolts + 0.1 * voltage;
        currentAim = Double.NaN;
        if (held && !wasHeld) triggerT = now;                  // trigger pressed (shooter on)
        wasHeld = held;
        if (!shooterOn) {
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
            lastBurstS = Double.NaN;
            lastBurstHits = 0;
            hits = 0;
            cappedPollen = -1;
            eachWaitS = -1;
            lastWaitS = -1;
            Arrays.fill(exits, Double.NaN);
            Arrays.fill(gapMs, Double.NaN);
            liveBurstNo = bursts + 1;
            lastExitRpm = Double.NaN;
            release3T = release4T = p3DoneT = Double.NaN;
            readySince = steadySince = -1;
            p2Assumed = pushedAgain = unsure = false;
            double reach = reach();
            for (int k = 0; k < N; k++) {
                double a = k == 0 ? startRpm(target) : plan != null ? plan.speeds[k] : target;
                aims[k] = nonstop() ? nonstopAim(target) : Math.min(a, k == 0 ? reachStart() : reach);
            }
        }
        wasFeeding = feeding;

        boolean newHit = detector.update(now, rpm, power, voltage, model,
                now - lastFeedTime < SHOT_FEED_WINDOW) > 0;
        // Double count: the same pollen still dragging the wheel (see SHOT_DOUBLE_GAP_S).
        if (burstActive && newHit && hits > 0 && hits <= N && now - lastHit < SHOT_DOUBLE_GAP_S
                && Math.abs(detector.getLastImpactRpm() - exits[hits - 1]) <= SHOT_DOUBLE_RPM) {
            newHit = false;
            doubleCounts++;
        }
        // Aimed burst: pollen 3 / 4 can only come once the supply restarted for them and had
        // time to bring them (FEED_LEAD3_S / FEED_LEAD4_S). A hit before that is a pollen counted
        // twice - or pollen 3 that came pressed against pollen 2: then the count is one behind
        // (pollen 4 will look like pollen 3), so this burst teaches only pollen 1.
        if (burstActive && newHit && aimed() && (hits == 2 || hits == 3)) {
            double rel = hits == 2 ? release3T : release4T, lead = hits == 2 ? FEED_LEAD3_S : FEED_LEAD4_S;
            if (hits == 2 && p2Assumed && Double.isNaN(release3T)) {
                // pollen 2 after all, late: it is pollen 2's speed, not a new pollen
                exits[1] = detector.getLastImpactRpm();
                lastExitRpm = exits[1];
                p2Assumed = false;
                newHit = false;
            } else if (Double.isNaN(rel) || now < rel + lead - 0.04) {
                newHit = false;
                doubleCounts++;
                if (hits == 2) unsure = true;
            }
        }
        if (burstActive && newHit) {
            lastHitGapMs = 1000 * (now - (hits == 0 ? feedStart : lastHit));
            if (hits < N) {
                gapMs[hits] = lastHitGapMs;
                hitTime[hits] = now;
                exits[hits] = detector.getLastImpactRpm();
                lastExitRpm = exits[hits];
            }
            hits++;
            lastHit = now;
            lastBurstS = now - triggerT;
            lastBurstHits = hits;
        }

        // Aimed burst: pollen 2 always comes within ~0.2 s of pollen 1 (it is already in the push
        // wheel). Not seen by then = it was counted with pollen 1: count it now, so the flywheel
        // climbs on to pollen 3's aim instead of waiting at pollen 2's late cap.
        if (burstActive && aimed() && hits == 1 && now - hitTime[0] >= HIT_MISSING_S) {
            hitTime[1] = now;
            hits = 2;
            p2Assumed = true;
            lastExitRpm = Double.NaN;                       // its speed was not seen
        }

        // Nonstop feed: slow from pollen 1's hit (or NONSTOP_SLOW_BY_S without one) until released.
        if (!feeding) slowFeed = false;
        else if (nonstop() && !fast() && burstActive && (hits >= 1 || now - feedStart >= NONSTOP_SLOW_BY_S)) slowFeed = true;

        // Burst over: all pollen out, or trigger released.
        if (burstActive && (hits >= BALLS_PER_BURST || !held)) {
            burstActive = false;
            finishBurst(target);
        }
        if (!burstActive && !feeding) liveBurstNo = 0;

        // Start speed for the next burst (re-planned between bursts only).
        liveTarget = target;
        double top = model.steadyRpm(1.0, voltage);                    // full-power speed now
        topRpm = topRpm <= 0 ? top : 0.9 * topRpm + 0.1 * top;
        if (!burstActive && (now - planT > 0.25 || !tagFor(target).equals(planTag))) {
            planTag = tagFor(target);
            plan = !MODEL_CONTROL ? null
                 : aimed() || nonstop() ? window.planAimed(planTag, reachStart(), reach()) : window.plan(planTag, topRpm);
            planT = now;
            // The same plan with no battery limit: what the battery costs (driver warning).
            ShotWindow.Plan free = aimed() && plan != null
                    ? window.planAimed(planTag, window.hi(planTag) + 400, window.hi(planTag) + 400) : null;
            batteryCostIn = free == null ? 0 : Math.max(0, free.expectedIn - plan.expectedIn);
        }

        if (!MODEL_CONTROL || !held) {
            readySince = steadySince = -1;
            return Double.NaN;
        }
        // Steady: the measured speed has not moved one speed step (43 rpm) since steadySince.
        if (steadySince < 0 || Math.abs(rpm - steadyRpm) > 45) {
            steadySince = now;
            steadyRpm = rpm;
        }
        fullPower = false;
        if (!burstActive && !feeding) {                     // spin-up wait: get to the start speed
            currentAim = nonstop() ? nonstopAim(target) : startRpm(target);
            if (Math.abs(rpm - currentAim) > BURST_READY_TOL_RPM) readySince = -1;
            else if (readySince < 0) readySince = now;
            if (!aimed() && !nonstop()) return hold(model, currentAim, rpm, voltage);
            // like pollen 1: full power up to the start speed, then hold it
            fullPower = rpm < currentAim - 15;
            return fullPower ? 1.0 : hold(model, currentAim, rpm, voltage);
        }
        if (!burstActive || !feeding || hits >= BALLS_PER_BURST) return Double.NaN;
        if (nonstop()) {
            // 16010's fusion controller: one speed for every pollen, full power below it.
            // Fast burst: full power all burst - pollen only ever take speed away.
            currentAim = aims[0];
            fullPower = fast() || rpm < currentAim - 15;
            return fullPower ? 1.0 : hold(model, currentAim, rpm, voltage);
        }
        int n = Math.min(hits, N - 1);
        if (n == 0) {
            // Pollen 1 starts squeezing ~0.1 s before it is detected, and every bit of speed it
            // lacks is missing for pollen 2-4 too: FULL power up to the start speed, then hold it.
            currentAim = aimed() ? aims[0] : startRpm(target);
            return rpm < currentAim - 15 ? 1.0 : hold(model, currentAim, rpm, voltage);
        }
        if (aimed()) {
            // Full power, never above this pollen's aim (pollen 2: LATE_CAP_RPM), so a late pollen
            // finds the flywheel waiting at its aim.
            currentAim = aims[n];
            double u = lateCap(n, 1.0, rpm, voltage, model, n == 1 ? LATE_CAP_RPM[1] : aims[n]);
            fullPower = u >= 0.999;
            return u;
        }
        double u;
        if (plan != null) {
            currentAim = plan.speeds[n];
            u = 1.0;
        } else {
            currentAim = target;
            double left = lastHit + BURST_GAP_S - now;
            u = left > 0.015 ? model.powerToReach(target, rpm, left, voltage) : hold(model, target, rpm, voltage);
            // Pollen come ~75 ms apart and the flywheel can only coast down (FLOAT): cutting power
            // mid-burst never slows it in time, it only leaves less speed for the next pollen.
            u = Math.max(u, Math.min(1, model.holdPower(target) * NOMINAL_VOLTAGE / voltage));
        }
        return lateCap(n, u, rpm, voltage, model, n < LATE_CAP_RPM.length ? LATE_CAP_RPM[n] : 0);
    }

    /** Aimed burst: the most pollen 3 / 4 may aim for, BURST_HEADROOM_RPM below full power now. */
    private double reach() {
        return topRpm > 0 ? topRpm - BURST_HEADROOM_RPM : SHOOTER_MAX_RPM;
    }

    /** Aimed burst: the most pollen 1 (the start speed) may aim for, BURST_START_HEADROOM_RPM below full power. */
    private double reachStart() {
        return topRpm > 0 ? topRpm - BURST_START_HEADROOM_RPM : SHOOTER_MAX_RPM;
    }

    private double startRpm(double target) {
        double max = aimed() || nonstop() ? reachStart() : SHOOTER_MAX_RPM;
        return Range.clip((plan != null ? plan.start : target + BURST_START_BOOST_RPM) - startBatteryTrim(),
                0, Math.min(max, SHOOTER_MAX_RPM));
    }

    private static double hold(FlywheelModel model, double aim, double rpm, double voltage) {
        return Range.clip((model.holdPower(aim) + model.kP() * (aim - rpm)) * NOMINAL_VOLTAGE / voltage, 0, 1);
    }

    /**
     * Late-pollen speed cap: while waiting for pollen n+1 the flywheel may not go above `cap`
     * (LATE_CAP_RPM[n], or the pollen's aim). On-time pollen leave below the cap at full power;
     * near the cap the power drops to just hold it (approached from below, so no coasting down).
     */
    private double lateCap(int n, double u, double rpm, double voltage, FlywheelModel model, double cap) {
        if (!(cap > 0) || rpm < cap - 15) return u;
        if (cappedPollen != n && !aimed()) {      // aimed burst: reaching the aim is the plan
            cappedPollen = n;
            lastAction = String.format(Locale.US, "Pollen %d late: flywheel held at %.0f rpm", n + 1, cap);
        }
        currentAim = cap;
        return Math.min(u, hold(model, cap, rpm, voltage));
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
        // Fewer than 4 counted: pollen 3 right behind pollen 2 may have looked like one hit (then
        // pollen 4 was counted as pollen 3: its speed would be learned with pollen 3's report), or
        // fewer were loaded. Simulation: 16 of 480 bursts were miscounted like that.
        lastUnsure = aimed() && (unsure || got < N);
        lastAimed = aimed();
        lastNonstop = nonstop();
        lastFast = fast();
        if (lastUnsure) for (int k = 1; k < N; k++) lastExits[k] = Double.NaN;   // learn pollen 1 only
        lastGapMs = gapMs.clone();
        lastTarget = target;
        lastAction = got + " pollen" + (lastUnsure ? " (count unsure: only pollen 1 is learned)" : "")
                + (lastFast ? " in " + getLastBurstInfo() + " (fast burst: scored, not learned)"
                   : lastNonstop ? " (nonstop feed: scored, not learned)" : "")
                + " - report them on gamepad 2 (RB = submit)";
    }

    // ================================================================ gamepad 2 report = learning

    /**
     * A report of the last burst (IN / LOW / HIGH / MISS per pollen). THE ONLY LEARNING: the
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
        }
        if (lastNonstop) {                                   // other burst shape: don't teach the window
            lastAction = String.format(Locale.US, "Report %d/%d IN (%s: scored, not learned)", in, reported,
                    lastFast ? "fast burst" : "nonstop feed");
            return;
        }

        String tag = tagFor(lastTarget);
        if (learnedBurst == bursts) window.undoLast();       // replaces this burst's earlier report
        window.learn(tag, codes, lastExits, lastAimed);
        learnedBurst = bursts;
        window.save();
        planT = -10;                                         // re-plan now
        double top = topRpm > 0 ? topRpm : lastTarget + 200;
        ShotWindow.Plan p = aimed() ? window.planAimed(tag, reachStart(), reach()) : window.plan(tag, top);
        lastAction = p == null
                ? String.format(Locale.US, "Report %d/%d IN learned - window %s needs an IN first", in, reported, tag)
                : aimed()
                ? String.format(Locale.US, "Report %d/%d IN learned%s. Aims %.0f / %.0f / %.0f, expect %.1f IN",
                        in, reported, lastUnsure ? " (pollen 1 only: count unsure)" : "", p.speeds[0], p.speeds[2], p.speeds[3], p.expectedIn)
                : String.format(Locale.US, "Report %d/%d IN learned. Window %.0f-%.0f -> next start %.0f, expect %.1f IN",
                        in, reported, p.lo, p.hi, p.start, p.expectedIn);
    }

    /** Undoes the last learned report. */
    public void undoReport() {
        if (learnedBurst < 0) {
            lastAction = "Nothing to undo";
            return;
        }
        window.undoLast();
        window.save();
        learnedBurst = -1;
        planT = -10;
        lastAction = "Undid the last report";
    }

    /** Window preset: Y (far speed) or A (everything else; the robot shoots from one spot). */
    private static String tagFor(double target) {
        return Math.abs(target - SHOOTER_FAR_RPM) < 1 && Math.abs(target - SHOOTER_NEAR_RPM) >= 1 ? "Y" : "A";
    }

    // ================================================================ status

    /** One-line summary of the window and its plan, for the init screen. */
    public String describeWindow(double target) {
        String tag = tagFor(target);
        if (!window.known(tag)) return "scoring window " + tag + ": no IN reported yet (start = target "
                + String.format(Locale.US, "%+.0f)", BURST_START_BOOST_RPM);
        ShotWindow.Plan p = window.plan(tag, topRpm > 0 ? topRpm : target + 200);
        return String.format(Locale.US, "scoring window %s: %.0f-%.0f rpm (%d reports) | pollen 2-4 leave -%.0f -%.0f -%.0f"
                        + " | pollen 1-4 land as if %+.0f %+.0f %+.0f %+.0f rpm%s",
                tag, window.lo(tag), window.hi(tag), window.count(tag),
                window.offset(1), window.offset(2), window.offset(3),
                window.shift(tag, 0), window.shift(tag, 1), window.shift(tag, 2), window.shift(tag, 3),
                p == null ? "" : String.format(Locale.US, " | start %.0f", p.start));
    }

    public void addTelemetry(Telemetry t, FlywheelModel model) {
        t.addLine(String.format(Locale.US, "MODEL CONTROL %s | %s", MODEL_CONTROL ? "ON" : "OFF (gp1 X)", model.describe()));
        t.addLine(String.format(Locale.US, "  gains kF %.7f kP %.6f kS %.3f", SHOOTER_KF, SHOOTER_KP, SHOOTER_KS));
        if (fast()) {
            t.addLine(String.format(Locale.US, "  FAST BURST (gp1 dpad right = aimed): start %.0f rpm (A/Y speed, at most %.0f"
                    + " below full power %.0f), supply full power, no stops | last burst %s", nonstopAim(liveTarget),
                    FAST_START_HEADROOM_RPM, topRpm, getLastBurstInfo()));
        } else if (nonstop()) {
            t.addLine(String.format(Locale.US, "  NONSTOP FEED (16010, gp1 dpad right): every pollen at %.0f rpm,"
                    + " supply %.0f%% from pollen 1 | top speed now %.0f", nonstopAim(liveTarget), 100 * SUPPLY_NONSTOP_SLOW, topRpm));
        } else if (plan != null) {
            StringBuilder sp = new StringBuilder();
            for (int k = 0; k < N; k++) sp.append(String.format(Locale.US, " %.0f(%2.0f%%)", plan.speeds[k], 100 * plan.chance[k]));
            t.addLine(String.format(Locale.US, "  WINDOW %s %.0f-%.0f | top speed now %.0f", planTag, plan.lo, plan.hi, topRpm));
            t.addLine("  plan rpm (chance IN):" + sp);
            t.addLine(String.format(Locale.US, "  -> %.1f of 4 expected IN", plan.expectedIn));
        } else {
            t.addLine(String.format(Locale.US, "  no window for %s yet: start = target %+.0f | top speed now %.0f",
                    planTag, BURST_START_BOOST_RPM, topRpm));
        }
        if (aimed()) {
            t.addLine(String.format(Locale.US, "  AIMED burst: full power %.0f rpm now; pollen 1 aims up to %.0f, pollen 3/4 up to %.0f",
                    topRpm, reachStart(), reach()));
            if (batteryCostIn >= BATTERY_WARN_IN) {
                t.addLine(String.format(Locale.US, "  !! BATTERY %.2f V: full power can't reach the best aims - costs ~%.1f IN"
                        + " per burst. Use a charged battery (13 V+)", startVolts, batteryCostIn));
            }
            if (now() - stuckT < 60) {
                t.addLine(String.format(Locale.US, "  !! FLYWHEEL WEAK: full power stopped %.0f rpm below an aim - roller rubbing"
                        + " or weak battery? Fix it, then run Shooter Test + Log", stuckShortRpm));
            }
        } else if (topRpm > 0 && liveTarget > 0 && topRpm < liveTarget + 150) {
            t.addLine(String.format(Locale.US, "  !! BATTERY: top %.0f is only %+.0f over the target - use a fresh battery",
                    topRpm, topRpm - liveTarget));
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

    /** The last pollen 4 wait and the battery it was stretched for. */
    public String getLastWaitInfo() { return lastWaitInfo; }
    /** Hits ignored as the same pollen counted twice, this run. */
    public int getDoubleCounts() { return doubleCounts; }
    public int getBurstsDone() { return bursts; }
    /** Burst number for the log while its supply is still running, else 0. */
    public int getLogBurst() { return liveBurstNo; }
    /** RPM right before the last pollen hit (its exit speed). */
    public double getLastExit() { return lastExitRpm; }
    /** ms between the last detected pollen and the one before it (pollen 1: since the supply started). */
    public double getLastHitGapMs() { return lastHitGapMs; }
    /** Aimed burst: the last burst's aim per pollen (rpm, as the robot sees it). */
    public double[] getAims() { return aims.clone(); }
    /** Planned speed for the next pollen, NaN when not planning. */
    public double getCurrentAim() { return currentAim; }
    public String getLastAction() { return lastAction; }
    /** 0-based index of the next pollen in the current burst. */
    public int getNextBall() { return Math.min(hits, N); }

    private static double[] nan() {
        double[] a = new double[N];
        Arrays.fill(a, Double.NaN);
        return a;
    }
}
