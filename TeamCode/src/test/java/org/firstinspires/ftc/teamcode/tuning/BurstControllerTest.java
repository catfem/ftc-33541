package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.control.FeedMotor;
import org.firstinspires.ftc.teamcode.control.FlywheelModel;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayDeque;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** The supply in a burst: it stops before the next pollen can follow the last one, and never keeps on stopping. */
public class BurstControllerTest {

    private static final FlywheelModel MODEL = new FlywheelModel(13272.8, 2781.9, 104.6);
    private static final double STEP = 0.001, VOLTS = 12.8;

    @Before public void noFiles() {
        ShooterGainStore.persist = false;
        AutoAdjust.forget();
    }
    @After public void filesAgain() {
        ShooterGainStore.persist = true;
        AUTO_ADJUST = true;
        AutoAdjust.forget();
    }

    private int touched, stops;
    private double lastStop;
    private final double[] left = new double[4], aim = new double[4];

    /** Pollen 1 touches after this much travel of the line (s at full speed), and the supply's start pulls the flywheel down at dipT. */
    private double first = POLLEN_TRAVEL_S[0], dipT = 99;
    /** The same for pollen 2-4, from the pollen before. */
    private double[] real = POLLEN_TRAVEL_S;
    private int tooEarly;                                // supply stops before pollen 1 was there
    private double dip = 80;                             // rpm
    private int countedMore;                             // pollen the controller counted before they touched

    /** 23 Dec 2026, burst 6: the supply's start looked like pollen 1 after 26 ms, and all the others were counted one too far. */
    @Test
    public void theSupplysOwnStartIsNotAPollen() {
        dip = 260;
        dipT = 0;
        for (double loop : new double[]{0.008, 0.016, 0.025}) {
            shoot(4, loop, 3);
            assertEquals("loop " + loop, 0, countedMore);
            assertEquals(4, touched);
        }
        double was = POLLEN_FIRST_SEEN_S;
        POLLEN_FIRST_SEEN_S = 0;                         // as before
        int before = 0;
        for (double loop : new double[]{0.008, 0.016, 0.025}) {
            shoot(4, loop, 3);
            before += countedMore;
        }
        POLLEN_FIRST_SEEN_S = was;
        assertTrue("before: counted too far", before > 0);
    }

    @Test
    public void theSupplyRunsUntilTheFirstPollenCanBeThere() {
        first = 0.077;                                   // a little late (much later: the stop ahead comes first, once)
        for (double loop : new double[]{0.008, 0.016, 0.025}) {
            for (dipT = 0; dipT < 0.045; dipT += 0.01) {
                shoot(4, loop, 3);
                assertEquals("loop " + loop + " dip at " + dipT, 0, tooEarly);
                assertEquals(4, touched);
            }
        }
        double was = POLLEN_TRAVEL_S[0];
        POLLEN_TRAVEL_S[0] = 0.01;                       // as before 23 Dec
        dipT = 0.02;
        shoot(4, 0.016, 3);
        POLLEN_TRAVEL_S[0] = was;
        assertTrue("before: a useless stop", tooEarly > 0);
    }

    /** 24 Dec 2026, burst at 151.6 s: the jittering reading looked like a touch again and again, and the supply stood 0.42 s before pollen 1. */
    @Test
    public void aJitteringReadingDoesNotStopTheSupply() {
        first = 0.11;                                    // pollen 1 lies a little further back
        twitch = 2 * 42.857;
        for (double loop : new double[]{0.006, 0.008, 0.016}) {
            shoot(4, loop, 4);
            assertEquals("loop " + loop, 4, touched);
            assertTrue("loop " + loop + ": the supply stood " + stoodBefore1 + " s", stoodBefore1 < 0.08);   // the one stop ahead
        }
        twitch = 3 * 42.857;                             // even a big one: once, not again and again
        shoot(4, 0.006, 4);
        double now = stoodBefore1;
        double on = SHOT_TOUCH_ON_RPM, fall = SHOT_TOUCH_FALL_RPM, confirm = POLLEN_STOP_CONFIRM_S, again = POLLEN_STOP_AGAIN_S;
        SHOT_TOUCH_ON_RPM = 40;                          // as before
        SHOT_TOUCH_FALL_RPM = 85;
        POLLEN_STOP_CONFIRM_S = 0.10;
        POLLEN_STOP_AGAIN_S = -9;
        shoot(4, 0.006, 4);
        SHOT_TOUCH_ON_RPM = on;
        SHOT_TOUCH_FALL_RPM = fall;
        POLLEN_STOP_CONFIRM_S = confirm;
        POLLEN_STOP_AGAIN_S = again;
        assertTrue("stood " + now + " s, before " + stoodBefore1 + " s", now < 0.2 && stoodBefore1 > now + 0.2);
    }
    /** The reading drops by this much (rpm) for 20 ms, every 60 ms. */
    private double twitch = 0;
    private double stoodBefore1;

    /** A burst with this many pollen in the robot: they need the measured supply travel, and take 330 rpm each. */
    private void shoot(int pollen, double loop, double seconds) { shoot(pollen, loop, seconds, 330); }

    private void shoot(int pollen, double loop, double seconds, double takes) {
        BurstController burst = shot = new BurstController();
        burst.setPreset(false);
        burst.setSpot(48.29, 0);                             // at the wall
        ArrayDeque<double[]> last = new ArrayDeque<>();
        double nextRead = 0, noisy = 0;
        double rpm = 4400, u = 0.9, next = 0, touchT = -1, atTouch = 0;
        FeedMotor line = new FeedMotor();                // the real supply: slow to start, and it follows the battery
        boolean runs = false;
        touched = stops = tooEarly = countedMore = 0;
        stoodBefore1 = 0;
        boolean ran = false;
        lastStop = -1;
        for (double t = 0; t < seconds; t += STEP) {
            rpm = MODEL.predict(rpm, u, STEP, volts);
            if (t - touchT < 0.03 && touched > 0) rpm -= takes * STEP / 0.03;
            line.update(t, runs ? 1 : 0, volts);
            if (t > dipT && t <= dipT + 0.02) rpm -= dip * STEP / 0.02;
            if (touched < pollen && line.getMoved() - atTouch >= (touched == 0 ? first : real[touched])) {
                left[touched++] = rpm;
                touchT = lastTouch = t;
                atTouch = line.getMoved();
            }
            last.addLast(new double[]{t, rpm});
            while (last.peekFirst()[0] < t - 0.05) last.removeFirst();
            if (t < next) continue;
            next = t + loop;
            double sum = 0;
            for (double[] r : last) sum += r[1];
            double read = Math.round(sum / last.size() / 42.857) * 42.857 - (t % 0.06 < 0.02 ? twitch : 0);
            if (jitter > 0) {
                if (t >= nextRead) {
                    noisy = Math.round((sum / last.size() + jitter * random.nextGaussian()) / 42.857) * 42.857;
                    nextRead = t + 0.014;
                }
                read = noisy;
            }
            boolean feeding = t >= wait;
            double p = burst.update(t, true, target, read, u, volts, MODEL, feeding, true);
            u = Double.isNaN(p) ? 0.9 : p;
            countedMore = Math.max(countedMore, burst.getNextBall() - touched);
            boolean run = feeding && !burst.holdSupply();
            if (runs && !run) {
                stops++;
                if (touched == 0) tooEarly++;
                lastStop = t;
            }
            ran |= run;
            if (ran && !run && touched == 0) stoodBefore1 += loop;
            runs = run;
            for (int k = 0; k < 4; k++) aim[k] = burst.getAims()[k];
            end = rpm;
        }
    }

    @Test public void eachPollenLeavesAtItsAim() {
        for (double loop : new double[]{0.010, 0.015, 0.020, 0.025}) {
            shoot(4, loop, 2);
            assertEquals("loop " + loop, 4, touched);
            for (int k = 1; k < 4; k++) assertEquals("loop " + loop + ", pollen " + (k + 1), aim[k], left[k], 90);
        }
    }

    /** A new grip layer: 480 rpm per pollen. Before AutoAdjust one was counted as two and the next came into a slow flywheel. */
    @Test public void aPollenThatTakesALotIsStillOnePollen() {
        double with = 0;
        for (double loop : new double[]{0.010, 0.015, 0.020, 0.025}) {
            AutoAdjust.forget();
            for (int burst = 1; burst <= 3; burst++) {
                shoot(4, loop, 3, 480);
                assertEquals("loop " + loop + ", burst " + burst, 4, touched);
                for (int k = 1; k < 4 && burst > 1; k++) {
                    assertEquals("loop " + loop + ", burst " + burst + ", pollen " + (k + 1), aim[k], left[k], 90);
                    with = Math.max(with, aim[k] - left[k]);
                }
            }
        }
        AUTO_ADJUST = false;
        double worst = 0, share = SHOT_REAL_SHARE;
        SHOT_REAL_SHARE = 0;                             // it would take the second count back
        for (double loop : new double[]{0.010, 0.015, 0.020, 0.025}) {
            shoot(4, loop, 3, 480);
            for (int k = 1; k < 4; k++) worst = Math.max(worst, aim[k] - left[k]);
        }
        SHOT_REAL_SHARE = share;
        assertTrue("a pollen leaves at most " + with + " rpm too slow, without it " + worst, worst > with + 25);
    }

    /** All 4 are out and the trigger is still held: the flywheel stays where pollen 4 left, for one counted twice and for the next burst. */
    @Test public void theFlywheelStaysAtTheLastAimWhileTheTriggerIsHeld() throws Exception {
        java.io.File file = java.io.File.createTempFile("window", ".txt");
        file.deleteOnExit();
        try (java.io.PrintWriter w = new java.io.PrintWriter(file)) {
            for (int k = 0; k < 4; k++) for (int v = 4040; v <= 4760; v += 40) w.printf("obs A %s %d %d%n", v < 4140 ? "LOW" : v > 4660 ? "HIGH" : "IN", v, k);
        }
        ShotWindow.simLoadFile = file;
        target = 5000;
        wait = 1;                                        // as on the robot: first the plan and the start speed, then the supply
        try {
            for (double loop : new double[]{0.010, 0.020}) {
                shoot(4, loop, 4);
                assertEquals(4, touched);
                assertTrue("aim " + aim[3], aim[3] < 4700);
                assertEquals("loop " + loop, aim[3], end, 60);
            }
        } finally {
            target = 4600;
            wait = 0;
            ShotWindow.simLoadFile = null;
        }
    }
    private double target = 4600, wait = 0, end;

    @Test public void theSupplyRunsOnWhenNoPollenComes() {
        for (int pollen = 0; pollen <= 2; pollen++) {
            shoot(pollen, 0.020, 3);
            assertEquals(pollen, touched);
            // for each pollen one stop ahead and one when its hit is seen, and a few looks for the pollen that never comes
            assertTrue(pollen + " pollen: " + stops + " stops, the last at " + lastStop + " s",
                    stops <= 2 * pollen + 1 + POLLEN_LOOKS_MORE && lastStop < 1.5);
        }
    }

    /** 24 Dec 2026: pollen 2 needs 84 ms of travel, the robot expected it after 72 and stopped it for nothing in 11 of 12 bursts. */
    @Test public void pollen2IsNotStoppedOnItsWay() {
        real = new double[]{0.068, 0.084, 0.067, 0.065};     // the logs of 23-24 Dec
        first = real[0];
        double[] set = POLLEN_TRAVEL_S;
        int now = 0, before = 0;
        try {
            for (double loop : new double[]{0.004, 0.007, 0.010, 0.015}) {
                shoot(4, loop, 3);
                assertEquals("loop " + loop, 4, touched);
                now += stops;
                POLLEN_TRAVEL_S = new double[]{0.072, 0.072, 0.068, 0.072};
                shoot(4, loop, 3);
                before += stops;
                POLLEN_TRAVEL_S = set;
            }
        } finally {
            POLLEN_TRAVEL_S = set;
            real = set;
        }
        assertTrue("stops " + now + ", before " + before, now < before);
    }

    // ------------------------------------------------------------------ false counts (25 Dec 2026)

    private BurstController shot;
    private double volts = VOLTS, jitter = 0;
    private java.util.Random random = new java.util.Random(1);

    /** Bursts with a reading that jitters as on the robot: {pollen 2-4 that left more than 100 rpm below their aim, counts taken back}. */
    private int[] jittering(int bursts, double share) {
        double was = SHOT_REAL_SHARE;
        SHOT_REAL_SHARE = share;
        jitter = 28;
        random = new java.util.Random(7);
        int slow = 0, back = 0;
        try {
            for (int i = 0; i < bursts; i++) {
                AutoAdjust.forget();
                shoot(4, 0.007, 3);
                assertEquals("burst " + i, 4, touched);
                for (int k = 1; k < 4; k++) if (left[k] < aim[k] - 100) slow++;
                back += shot.getFalseHits();
            }
        } finally {
            SHOT_REAL_SHARE = was;
            jitter = 0;
        }
        return new int[]{slow, back};
    }

    /** The reading's jitter looks like a pollen now and then: counted, the robot is one ahead and the last pollen leaves without its aim. */
    @Test public void aCountThatTookNoSpeedIsTakenBack() {
        int[] now = jittering(150, SHOT_REAL_SHARE), before = jittering(150, 0);
        String what = "too slow: " + now[0] + ", before " + before[0] + "; taken back " + now[1];
        assertTrue(what, now[1] > 0 && before[1] == 0);
        assertTrue(what, now[0] < 0.6 * before[0]);
    }

    /** Without jitter nothing is taken back, not even from pollen that take little or a lot. */
    @Test public void aRealPollenIsNeverTakenBack() {
        for (double takes : new double[]{230, 330, 480}) for (double loop : new double[]{0.005, 0.010, 0.020}) {
            AutoAdjust.forget();
            shoot(4, loop, 3, takes);
            assertEquals(4, touched);
            assertEquals("takes " + takes + ", loop " + loop, 0, shot.getFalseHits());
        }
    }

    /** The speed noted for a pollen is the one it had, not the highest of the jittering readings before it. */
    @Test public void theNotedSpeedIsTheRealOne() {
        jitter = 28;
        double sum = 0;
        int n = 0;
        try {
            for (int i = 0; i < 60; i++) {
                AutoAdjust.forget();
                shoot(1, 0.007, 0.6);
                if (Double.isNaN(shot.getLastExit())) continue;
                sum += shot.getLastExit() - left[0];
                n++;
            }
        } finally {
            jitter = 0;
        }
        assertTrue("" + n, n > 50);
        assertEquals(0, sum / n, 20);
    }

    /** A full battery takes something off the aims. A report must not teach these lower speeds as the normal ones, or the next aims lose it twice. */
    @Test public void aReportOnAFullBatteryDoesNotLowerTheAimsTwice() throws Exception {
        java.io.File file = java.io.File.createTempFile("window", ".txt");
        file.deleteOnExit();
        try (java.io.PrintWriter w = new java.io.PrintWriter(file)) {
            for (int k = 0; k < 4; k++) for (int v = 4040; v <= 4760; v += 40) w.printf("obs A %s %d %d%n", v < 4170 ? "LOW" : v > 4590 ? "HIGH" : "IN", v, k);
        }
        ShotWindow.simLoadFile = file;
        BurstController.simClock = () -> 0;
        volts = 14.2;
        wait = 1.5;
        target = 5000;
        try {
            shoot(4, 0.007, 4);
            assertEquals(4, touched);
            assertTrue("trim " + shot.startBatteryTrim(), shot.startBatteryTrim() > 20);
            double[] noted = shot.getLastExits();
            BallReport.Status[] in = {BallReport.Status.IN, BallReport.Status.IN, BallReport.Status.IN, BallReport.Status.IN};
            shot.applyReport(in);
            double[] learned = shot.learnedSpeeds();
            for (int k = 0; k < 4; k++) assertEquals("pollen " + (k + 1), noted[k] + shot.startBatteryTrim(), learned[k], 1);
        } finally {
            volts = VOLTS;
            wait = 0;
            target = 4600;
            BurstController.simClock = null;
            ShotWindow.simLoadFile = null;
        }
    }

    // ------------------------------------------------------------------ a full battery (24 Dec 2026, evening)

    private double over, arrived, aimMoved;

    /**
     * The flywheel from standing to 2.5 s later, no trigger. The battery gives less the more the flywheel pulls, the reading is a 50 ms
     * average in steps, and a planned power is set at the start of the next loop, as on the robot. Fills over (rpm above the aim after
     * it got there), arrived (s) and aimMoved (rpm).
     */
    private void spinUp(double battery, double loop) throws java.io.IOException {
        burstWithAWindow();
        ArrayDeque<double[]> last = new ArrayDeque<>();
        double rpm = 0, u = 0, planned = 0, volts = battery, next = 0, least = 9999, most = 0, aim = 0;
        over = arrived = 0;
        for (double t = 0; t < 1; t += loop) lit.update(t, false, 0, 0, 0, battery, HUB, false, false);      // the shooter off
        for (double t = 1; t < 3.5; t += STEP) {
            volts = battery - BATTERY_OHMS * org.firstinspires.ftc.teamcode.subsystems.Shooter.batteryAmps(u, rpm, battery);
            rpm = HUB.predict(rpm, u, STEP, volts);
            if (aim > 0 && rpm >= aim - BURST_READY_TOL_RPM && arrived == 0) arrived = t - 1;
            if (arrived > 0) {
                over = Math.max(over, rpm - aim);
                least = Math.min(least, aim);
                most = Math.max(most, aim);
            }
            last.addLast(new double[]{t, rpm});
            while (last.peekFirst()[0] < t - 0.05) last.removeFirst();
            if (t < next) continue;
            next = t + loop;
            double sum = 0;
            for (double[] r : last) sum += r[1];
            u = planned;
            planned = lit.update(t, true, 5000, Math.round(sum / last.size() / 42.857) * 42.857, u, volts, HUB, false, false);
            aim = lit.getCurrentAim();
        }
        aimMoved = most - least;
    }

    /** The average of five aims: how far one of them is shot over depends on where it lies between two steps of the reading (3-53 rpm). */
    private double[] spinUps(double battery, double loop) throws java.io.IOException {
        double sumOver = 0, sumArrived = 0, trim = POLLEN_TRIM_RPM[0];
        try {
            for (int k = -2; k <= 2; k++) {
                POLLEN_TRIM_RPM[0] = trim + 16 * k;
                AutoAdjust.forget();                         // what it learned from the last spin-up would move this one's aims
                spinUp(battery, loop);
                assertTrue(arrived > 0);
                sumOver += over / 5;
                sumArrived += arrived / 5;
            }
        } finally {
            POLLEN_TRIM_RPM[0] = trim;
        }
        return new double[]{sumOver, sumArrived};
    }

    @Test public void theFlywheelStopsAtItsAimOnAFullBattery() throws java.io.IOException {
        for (double loop : new double[]{0.005, 0.010, 0.015}) for (double battery : new double[]{12.8, 13.7}) {
            double[] now = spinUps(battery, loop), before;
            SHOOTER_SEE_NOW = false;
            try {
                before = spinUps(battery, loop);
            } finally {
                SHOOTER_SEE_NOW = true;
            }
            String what = battery + " V, loop " + loop + ": " + now[0] + " rpm over, before " + before[0] + "; there after " + now[1] + " s, before " + before[1];
            assertTrue(what, now[0] < 40 && now[0] < before[0] - (battery > 13 ? 20 : 3));
            assertTrue(what, now[1] <= before[1] + loop);                   // and at most one loop later
        }
    }

    @Test public void theFlywheelsOwnPushDoesNotMoveTheAim() throws java.io.IOException {
        for (double loop : new double[]{0.005, 0.010, 0.020}) {
            spinUp(13.7, loop);
            assertTrue("loop " + loop + ": the aim moved " + aimMoved + " rpm", aimMoved < 12);            // was 70-110
            assertEquals("loop " + loop, BATTERY_START_RPM_PER_V * (13.7 - SHOT_LIGHT_HOLD_V - BATTERY_START_REF_V), lit.startBatteryTrim(), 5);
        }
    }

    /** AutoAdjust lets pollen 2-4 wait for more speed: then the flywheel has to go there, or the supply stands until the longest wait. */
    @Test public void aPollenThatWaitsForMoreSpeedGetsIt() {
        target = 4300;
        try {
            for (double loop : new double[]{0.006, 0.012}) {
                AutoAdjust.forget();
                shoot(4, loop, 3);
                double normal = lastTouch;
                AutoAdjust.forget();
                for (int i = 0; i < 2; i++) for (int k = 1; k < 4; k++) AutoAdjust.shared().left(k, 4300, 4200);
                assertEquals(60, AutoAdjust.shared().getExtra(1), 1);
                shoot(4, loop, 3);
                assertEquals("loop " + loop, 4, touched);
                assertTrue("loop " + loop + ": pollen 4 after " + lastTouch + " s, normally " + normal, lastTouch < normal + 0.5);
            }
        } finally {
            target = 4600;
        }
    }
    private double lastTouch;

    // ------------------------------------------------------------------ the battery for the light

    private static final FlywheelModel HUB = new FlywheelModel(12496.436, 2628.063, 208.4456);
    private BurstController lit;
    private double litT;

    private void burstWithAWindow() throws java.io.IOException {
        java.io.File file = java.io.File.createTempFile("window", ".txt");
        file.deleteOnExit();
        try (java.io.PrintWriter w = new java.io.PrintWriter(file)) {
            for (int k = 0; k < 4; k++) for (int v = 4040; v <= 4760; v += 40) w.printf("obs A %s %d %d%n", v < 4170 ? "LOW" : v > 4590 ? "HIGH" : "IN", v, k);
        }
        ShotWindow.simLoadFile = file;
        try {
            lit = new BurstController();
        } finally {
            ShotWindow.simLoadFile = null;
        }
        lit.setPreset(false);
        lit.setSpot(48.29, 0);                               // at the wall
        litT = 0;
    }

    /** @return the most and the least the light missed (rpm) in these seconds at this voltage */
    private double[] battery(double seconds, double volts, boolean shooterOn) {
        double most = 0, least = 9999;
        for (double end = litT + seconds; litT < end; litT += 0.005) {
            lit.update(litT, shooterOn, 5000, shooterOn ? 4300 : 0, shooterOn ? 0.9 : 0, volts, HUB, false, false);
            most = Math.max(most, lit.getShortRpm());
            least = Math.min(least, lit.getShortRpm());
        }
        return new double[]{most, least};
    }

    @Test public void aMotorsStartIsNoWeakBattery() throws java.io.IOException {
        burstWithAWindow();
        for (boolean on : new boolean[]{true, false}) {
            assertTrue(battery(6, 12.2, on)[0] < SHOT_LIGHT_SHORT_RPM);
            for (int i = 0; i < 10; i++) {                   // a burst, or driving off: 8-10 V again and again
                assertTrue("on " + on, battery(0.6, 9.0, on)[0] < SHOT_LIGHT_SHORT_RPM);
                assertTrue("on " + on, battery(1.0, 12.1, on)[0] < SHOT_LIGHT_SHORT_RPM);
            }
        }
    }

    @Test public void aWeakBatteryIsSeenWithTheShooterOffToo() throws java.io.IOException {
        burstWithAWindow();
        battery(6, 12.4, true);
        battery(2 * SHOT_LIGHT_DIP_S + 1, 11.0, false);      // the shooter off, and the battery runs down
        assertTrue("" + lit.getShortRpm(), battery(1, 11.0, false)[1] > SHOT_LIGHT_SHORT_RPM);
        for (int i = 0; i < 10; i++) {                       // the motors brake: 13 V for a moment
            battery(0.06, 13, false);
            assertTrue("" + lit.getShortRpm(), battery(1, 11.0, false)[1] > SHOT_LIGHT_SHORT_RPM);
        }
        assertTrue(battery(2 * SHOT_LIGHT_DIP_S + 1, 11.0, true)[1] > SHOT_LIGHT_SHORT_RPM);
        assertTrue(lit.isBatteryLow());
        battery(3, 12.6, false);                             // a new battery
        assertTrue(battery(1, 12.6, false)[0] < SHOT_LIGHT_SHORT_RPM);
        assertFalse(lit.isBatteryLow());
        lit.setSpot(48.29, 0, 700);                          // driving away: more than this battery gives, but it isn't empty
        assertTrue(battery(1, 12.0, false)[1] > SHOT_LIGHT_SHORT_RPM);
        assertFalse(lit.isBatteryLow());
    }

    /** The faster burst only on a battery that has the power for it, and no jump of the aims in between. */
    @Test public void aWeakBatteryGivesUpNothingForTime() throws java.io.IOException {
        for (double[] v : new double[][]{{11.8, BURST_GIVE_UP_WEAK}, {12.3, BURST_GIVE_UP_WEAK}, {12.6, (BURST_GIVE_UP_WEAK + BURST_GIVE_UP) / 2},
                {12.9, BURST_GIVE_UP}, {13.7, BURST_GIVE_UP}}) {
            burstWithAWindow();
            battery(20, v[0], false);
            assertEquals(v[0] + " V", v[1], lit.giveUp(), 0.002);
        }
    }
}
