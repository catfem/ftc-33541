package org.firstinspires.ftc.teamcode.calib;

import org.firstinspires.ftc.teamcode.calib.Part.State;
import org.firstinspires.ftc.teamcode.control.CalibSim;
import org.junit.Test;

import java.util.Random;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.*;

/** Auto Calibrate's driving part with simulated robots (wheels that slip, battery, delays) at a wall. */
public class DriveCalibrationTest {

    private interface Change { void on(CalibSim s); }

    private static CalibSim robot(int k) {
        CalibSim s = new CalibSim(k, 0.3, 2);
        s.podLeft = 28;
        s.podAhead = 170;
        return s;
    }

    /** Holds the trigger to the end. */
    private static DriveCalibration run(CalibSim sim) {
        DriveCalibration c = new DriveCalibration(sim);
        while (!c.run(sim.t)) {
            sim.loop();
            assertTrue("never ends: " + c.getSays(), sim.t < 200);
        }
        assertArrayEquals("over: everything off", new double[3], sim.told(), 0);
        for (int i = 0; i < 30; i++) sim.loop();
        return c;
    }

    private static void check(String name, CalibSim s, DriveCalibration c, double pod) {
        String all = name + ": " + c.getSays();
        assertEquals(all, State.DONE, c.getState());
        assertEquals(all, s.signF, c.forwardSign, 0);
        assertEquals(all, s.signS, c.sidewaysSign, 0);
        double podLeft = -c.forwardSign * c.forwardPerRad / s.ticks, podAhead = c.sidewaysSign * c.sidewaysPerRad / s.ticks;
        assertEquals(all, s.podLeft, podLeft, pod);
        assertEquals(all, s.podAhead, podAhead, pod);
        assertEquals(all, s.gyro, c.gyroSays, 0.0005);
        assertEquals(all, s.drift, c.driftDegMin, 0.1);
        // its size, with its width known: from the point it turns about, which the pods follow
        double back = (s.left + s.right - c.left - c.right) / 2, ahead = (s.podAhead - podAhead) / 25.4, toLeft = (s.podLeft - podLeft) / 25.4;
        assertEquals(all, s.back + ahead, back, 0.2);
        assertEquals(all, s.front - ahead, c.front + back, 0.2);
        assertEquals(all, s.left - toLeft, c.left + back, 0.2);
        assertEquals(all, s.right + toLeft, c.right + back, 0.2);
        assertEquals(all, 0, c.closed, 0.2);
    }

    @Test public void measuresTheOdometryByItself() {
        for (int k = 0; k < CalibSim.robots(); k++) {
            CalibSim s = robot(k);
            s.gyro = k % 2 == 0 ? 1.004 : 0.997;
            s.drift = k % 3 - 1;
            s.left = 7.6;
            s.front = 9.2;
            DriveCalibration c = run(s);
            check("robot " + k, s, c, k < 6 ? 12 : 1.5);                        // aluminium: LB pulls less, it turns about a point ~10 mm off the middle
            assertTrue("robot " + k + " took " + s.t + " s", s.t < 90);
            assertTrue("6 ft in front, 3 ft to each side: " + s.farthest + ", " + s.sideways, s.farthest + 11.5 < 48 && s.sideways + 11.5 < 24);
            assertTrue("slowly: " + s.fastest, s.fastest < 30);
        }
    }

    @Test public void findsPodsOnEverySideCountingEitherWay() {
        for (int i = 0; i < 16; i++) {
            CalibSim s = robot(6 + i % 6);
            s.signF = (i & 1) == 0 ? 1 : -1;
            s.signS = (i & 2) == 0 ? 1 : -1;
            s.podLeft = (i & 4) == 0 ? 53 : -53;
            s.podAhead = (i & 8) == 0 ? 142 : -142;
            check("pods " + i, s, run(s), 1.5);
        }
    }

    @Test public void podsThatCountMoreOrLessStillWork() {
        for (double scale : new double[]{0.95, 1.05}) {
            CalibSim s = robot(7);
            s.ticks *= scale;
            DriveCalibration c = run(s);
            assertEquals(c.getSays(), State.DONE, c.getState());
            assertEquals(170, c.sidewaysPerRad / s.ticks, 1.5);
        }
    }

    private static void fails(String name, String why, double farthest, Change change) {
        for (int k : new int[]{0, 2, 9, 13}) {
            CalibSim s = robot(k);
            change.on(s);
            DriveCalibration c = run(s);
            assertEquals(name + " (robot " + k + "): " + c.getSays(), State.FAILED, c.getState());
            assertTrue(name + " (robot " + k + "): " + c.getSays(), c.getSays().contains(why));
            assertTrue(name + " (robot " + k + ") went " + s.farthest + " in from the wall", s.farthest < farthest);
            assertTrue(name + " (robot " + k + ") went " + s.fastest + " in/s", s.fastest < 35);
        }
    }

    /** Every one of them would give wrong numbers, or a robot that runs away in TeleOp. */
    @Test public void whatIsWrongIsNamedAndStopsIt() {
        fails("motors run backwards", "run backwards", 14, s -> s.way = new double[]{-1, -1, -1, -1});
        fails("left side backwards", "run backwards", 14, s -> s.way = new double[]{-1, -1, 1, 1});
        fails("not at the wall", "flat on the wall", 24, s -> s.b[0] += 12 * 0.0254);
        fails("left and right motors swapped", "swapped", 40, s -> s.plug = new int[]{2, 3, 0, 1});
        fails("Pinpoint upside down", "upside down", 40, s -> s.gyro = -1);
        fails("front and back motors swapped", "LF <-> LB", 66, s -> s.plug = new int[]{1, 0, 3, 2});
        fails("a motor without power", "without power", 45, s -> s.way = new double[]{1, 0, 1, 1});
        fails("pod plugs swapped", "plugs are swapped", 20, s -> s.plugsSwapped = true);
        fails("something in the way", "in the way", 20, s -> s.block = 22);
        fails("the Pinpoint is silent", "doesn't answer", 8, s -> s.silent = true);
        fails("the gyro's scale is far off", "gyro", 40, s -> s.gyro = 1.03);
    }

    @Test public void aPodThatSticksOneWayIsFound() {
        fails("forward pod dead backward", "forward pod", 40, s -> s.backward = 0);
        fails("forward pod half backward", "forward pod", 40, s -> s.backward = 0.5);
        fails("forward pod 10 % less backward", "forward pod counts 1", 42, s -> s.backward = 0.9);
        fails("sideways pod dead to the right", "sideways pod", 40, s -> s.rightward = 0);
        fails("sideways pod 10 % less to the right", "sideways pod counts 1", 42, s -> s.rightward = 0.9);
    }

    /** The driver lets go again and again, and pushes the robot while it stands. */
    @Test public void lettingGoStopsItAndItGoesOn() {
        for (int seed = 0; seed < 8; seed++) {
            CalibSim s = robot(seed * 2);
            s.gyro = 1.003;
            Random random = new Random(seed);
            DriveCalibration c = new DriveCalibration(s);
            boolean over = false;
            double next = 3;
            while (!over && s.t < 300) {
                over = c.run(s.t);
                s.loop();
                if (s.t < next || over) continue;
                next = s.t + 2 + 9 * random.nextDouble();
                for (int i = 0; i < 40; i++) {
                    c.rest(s.t);
                    assertArrayEquals("let go: off at once", new double[3], s.told(), 0);
                    s.loop();
                    if (i == 30 && s.b[0] / 0.0254 > 20) s.carry(2 * random.nextDouble() - 1, 2 * random.nextDouble() - 1, 6 * random.nextDouble() - 3);
                }
                assertEquals("it stands", 0, Math.hypot(s.b[3], s.b[4]), 0.01);
            }
            check("let go, " + seed, s, c, seed < 3 ? 12 : 2.5);
        }
    }

    @Test public void drivesOutForTheTape() {
        CalibSim s = robot(0);
        s.ticks *= 1.03;                                                         // the pods count 3 % too much
        DriveCalibration c = DriveCalibration.forTape(s);
        while (!c.run(s.t)) s.loop();
        double real = s.b[0] / 0.0254 - s.back;
        assertEquals(State.DONE, c.getState());
        assertEquals(CAL_TAPE_IN / 1.03, real, 1.5);
        assertEquals(s.ticks, c.outCounts / real / 25.4, 0.05);
    }
}
