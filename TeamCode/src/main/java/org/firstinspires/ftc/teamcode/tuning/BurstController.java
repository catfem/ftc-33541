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
 * While the right trigger is held (MODEL_CONTROL on):
 *   spin-up wait  the flywheel goes to the START SPEED: the scoring window's plan (ShotWindow), or
 *                 target + BURST_START_BOOST_RPM while this preset has no IN reported yet;
 *                 lowered on a high battery (startBatteryTrim)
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
        if (!burstActive || BALLS_PER_BURST != N) return false;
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
            hits = 0;
            cappedPollen = -1;
            eachWaitS = -1;
            lastWaitS = -1;
            Arrays.fill(exits, Double.NaN);
            Arrays.fill(gapMs, Double.NaN);
            liveBurstNo = bursts + 1;
            lastExitRpm = Double.NaN;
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
        }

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
            plan = MODEL_CONTROL ? window.plan(planTag, topRpm) : null;
            planT = now;
        }

        if (!MODEL_CONTROL || !held) return Double.NaN;
        if (!burstActive && !feeding) {                     // spin-up wait: get to the start speed
            currentAim = startRpm(target);
            return hold(model, currentAim, rpm, voltage);
        }
        if (!burstActive || !feeding || hits >= BALLS_PER_BURST) return Double.NaN;
        int n = Math.min(hits, N - 1);
        if (n == 0) {
            // Pollen 1 starts squeezing ~0.1 s before it is detected, and every bit of speed it
            // lacks is missing for pollen 2-4 too: FULL power up to the start speed, then hold it.
            currentAim = startRpm(target);
            return rpm < currentAim - 15 ? 1.0 : hold(model, currentAim, rpm, voltage);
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
        return lateCap(n, u, rpm, voltage, model);
    }

    private double startRpm(double target) {
        return Range.clip((plan != null ? plan.start : target + BURST_START_BOOST_RPM) - startBatteryTrim(),
                0, SHOOTER_MAX_RPM);
    }

    private static double hold(FlywheelModel model, double aim, double rpm, double voltage) {
        return Range.clip((model.holdPower(aim) + model.kP() * (aim - rpm)) * NOMINAL_VOLTAGE / voltage, 0, 1);
    }

    /**
     * Late-pollen speed cap: while waiting for pollen n+1 the flywheel may not go above
     * LATE_CAP_RPM[n]. On-time pollen leave below the cap at full power; near the cap the power
     * drops to just hold it (approached from below, so no coasting down needed).
     */
    private double lateCap(int n, double u, double rpm, double voltage, FlywheelModel model) {
        if (n >= LATE_CAP_RPM.length || LATE_CAP_RPM[n] <= 0 || rpm < LATE_CAP_RPM[n] - 15) return u;
        double cap = LATE_CAP_RPM[n];
        if (cappedPollen != n) {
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
        lastGapMs = gapMs.clone();
        lastTarget = target;
        lastAction = got + " pollen - report them on gamepad 2 (RB = submit)";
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

        String tag = tagFor(lastTarget);
        if (learnedBurst == bursts) window.undoLast();       // replaces this burst's earlier report
        window.learn(tag, codes, lastExits);
        learnedBurst = bursts;
        window.save();
        planT = -10;                                         // re-plan now
        ShotWindow.Plan p = window.plan(tag, topRpm > 0 ? topRpm : lastTarget + 200);
        lastAction = p == null
                ? String.format(Locale.US, "Report %d/%d IN learned - window %s needs an IN first", in, reported, tag)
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
        if (plan != null) {
            StringBuilder sp = new StringBuilder();
            for (int k = 0; k < N; k++) sp.append(String.format(Locale.US, " %.0f(%2.0f%%)", plan.speeds[k], 100 * plan.chance[k]));
            t.addLine(String.format(Locale.US, "  WINDOW %s %.0f-%.0f | top speed now %.0f", planTag, plan.lo, plan.hi, topRpm));
            t.addLine("  plan rpm (chance IN):" + sp);
            t.addLine(String.format(Locale.US, "  -> %.1f of 4 expected IN", plan.expectedIn));
        } else {
            t.addLine(String.format(Locale.US, "  no window for %s yet: start = target %+.0f | top speed now %.0f",
                    planTag, BURST_START_BOOST_RPM, topRpm));
        }
        if (topRpm > 0 && liveTarget > 0 && topRpm < liveTarget + 150) {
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
