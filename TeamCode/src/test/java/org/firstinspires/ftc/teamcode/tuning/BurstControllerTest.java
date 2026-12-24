package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.control.FeedMotor;
import org.firstinspires.ftc.teamcode.control.FlywheelModel;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayDeque;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;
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
        BurstController burst = new BurstController();
        burst.setPreset(false);
        ArrayDeque<double[]> last = new ArrayDeque<>();
        double rpm = 4400, u = 0.9, next = 0, touchT = -1, atTouch = 0;
        FeedMotor line = new FeedMotor();                // the real supply: slow to start, and it follows the battery
        boolean runs = false;
        touched = stops = tooEarly = countedMore = 0;
        stoodBefore1 = 0;
        boolean ran = false;
        lastStop = -1;
        for (double t = 0; t < seconds; t += STEP) {
            rpm = MODEL.predict(rpm, u, STEP, VOLTS);
            if (t - touchT < 0.03 && touched > 0) rpm -= takes * STEP / 0.03;
            line.update(t, runs ? 1 : 0, VOLTS);
            if (t > dipT && t <= dipT + 0.02) rpm -= dip * STEP / 0.02;
            if (touched < pollen && line.getMoved() - atTouch >= (touched == 0 ? first : POLLEN_TRAVEL_S[touched])) {
                left[touched++] = rpm;
                touchT = t;
                atTouch = line.getMoved();
            }
            last.addLast(new double[]{t, rpm});
            while (last.peekFirst()[0] < t - 0.05) last.removeFirst();
            if (t < next) continue;
            next = t + loop;
            double sum = 0;
            for (double[] r : last) sum += r[1];
            double read = Math.round(sum / last.size() / 42.857) * 42.857 - (t % 0.06 < 0.02 ? twitch : 0);
            boolean feeding = t >= wait;
            double p = burst.update(t, true, target, read, u, VOLTS, MODEL, feeding, true);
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
        double worst = 0;
        for (double loop : new double[]{0.010, 0.015, 0.020, 0.025}) {
            shoot(4, loop, 3, 480);
            for (int k = 1; k < 4; k++) worst = Math.max(worst, aim[k] - left[k]);
        }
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
            // for each pollen one stop ahead and one when its hit is seen, and one ahead for the pollen that never comes
            assertTrue(pollen + " pollen: " + stops + " stops, the last at " + lastStop + " s", stops <= 2 * pollen + 1 && lastStop < 1.5);
        }
    }
}
