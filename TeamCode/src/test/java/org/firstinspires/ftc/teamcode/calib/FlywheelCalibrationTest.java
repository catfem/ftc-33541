package org.firstinspires.ftc.teamcode.calib;

import org.firstinspires.ftc.teamcode.calib.Part.State;
import org.firstinspires.ftc.teamcode.control.FlywheelModel;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.util.Random;

import static org.junit.Assert.*;

public class FlywheelCalibrationTest {

    @Rule public final TemporaryFolder folder = new TemporaryFolder();

    /** The flywheel of the Shooter Test of 19 Dec 18:22, on a battery that sags; it coasts on its own. */
    private static class Wheel implements FlywheelCalibration.Flywheel {
        final FlywheelModel m = new FlywheelModel(13272.8, 2781.9, 104.6);
        final Random random = new Random(1);
        double rpm = 0, power = 0, read = 0, tau = 1.9, floor = 300;
        boolean dead = false;

        @Override public void power(double p) { power = p; }
        @Override public double getRpm() { return read; }
        @Override public double getVolts() { return 12.9 - 1.3 * power * Math.max(0, 1 - rpm / 7000); }

        void step(double dt) {
            read = Math.max(0, rpm + 12 * random.nextGaussian());
            for (int i = 0; i < 20 && !dead; i++) rpm = Math.max(0, rpm + dt / 20 * (power > 0 ? m.push(power, getVolts()) - m.drag(rpm) : (floor - rpm) / tau));
        }
    }

    private final Wheel wheel = new Wheel();
    private FlywheelCalibration part;

    @Before public void part() { part = new FlywheelCalibration(wheel, folder.getRoot()); }

    private int logs() {
        File[] f = folder.getRoot().listFiles();
        return f == null ? 0 : f.length;
    }

    @Test public void measuresMotorWheelAndCoasting() {
        double t = 0;
        while (!part.run(t)) {
            wheel.step(0.012);
            t += 0.012;
            assertTrue(t < 30);
        }
        assertEquals(part.getSays(), State.DONE, part.getState());
        assertEquals("off at the end", 0, wheel.power, 0);
        assertEquals(wheel.m.freeRpm(), part.model.freeRpm, 90);
        assertEquals(wheel.m.tau(), part.model.tau, 0.03);
        assertEquals("rpm/s it loses at 4500", (4500 - 300) / 1.9, (4500 - part.coastFloor) / part.coastTau, 80);
        part.rest(t);                                                            // the end of every part
        assertEquals(1, logs());
    }

    /** Loops of 0.05 ms, as on the PC: the log's times have only 4 digits. */
    @Test public void fastLoopsDontSpoilIt() {
        double t = 0;
        while (!part.run(t)) {
            wheel.step(0.00005);
            t += 0.00005;
        }
        assertEquals(part.getSays(), State.DONE, part.getState());
        assertEquals(wheel.m.freeRpm(), part.model.freeRpm, 90);
    }

    @Test public void lettingGoStopsItAndTheNextTimeItBeginsAgain() {
        double t = 0;
        for (; t < 6; t += 0.012) { assertFalse(part.run(t)); wheel.step(0.012); }
        part.rest(t);
        assertEquals(0, wheel.power, 0);
        assertEquals("the broken log is gone", 0, logs());
        for (double end = t + 5; t < end; t += 0.012) { part.rest(t); wheel.step(0.012); }
        while (!part.run(t)) { wheel.step(0.012); t += 0.012; }
        assertEquals(part.getSays(), State.DONE, part.getState());
        assertEquals(wheel.m.freeRpm(), part.model.freeRpm, 90);
    }

    @Test public void aFlywheelThatDoesntTurnFailsSoon() {
        wheel.dead = true;
        double t = 0;
        while (!part.run(t)) { wheel.step(0.012); t += 0.012; }
        assertEquals(State.FAILED, part.getState());
        assertTrue("" + t, t < 4);
        assertEquals(0, wheel.power, 0);
    }
}
