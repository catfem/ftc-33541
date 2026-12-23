package org.firstinspires.ftc.teamcode.calib;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.calib.Part.State;
import org.firstinspires.ftc.teamcode.control.CalibSim;
import org.firstinspires.ftc.teamcode.tuning.OdometryStore;
import org.firstinspires.ftc.teamcode.tuning.ShooterGainStore;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.BufferedReader;
import java.io.File;
import java.io.IOException;
import java.io.StringReader;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;

import static org.junit.Assert.*;

/** From the first part to save and undo, with the simulated robot. */
public class CalibrationTest {

    @Rule public final TemporaryFolder folder = new TemporaryFolder();
    private final Map<Item, Double> before = new EnumMap<>(Item.class);
    private boolean checked;

    private final CalibSim sim = new CalibSim(1, 0.2, 1);
    private final Calibration.Parts parts = new Calibration.Parts();
    private double servo = -1;
    private int near = 60;
    private int readings = 0;

    @Before public void pc() {
        OdometryStore.persist = ShooterGainStore.persist = false;
        checked = OdometryStore.checked;
        OdometryStore.checked = false;
        CalibrationStore.folder = folder.getRoot();
        CalibrationStore.load();                                                // as at INIT: no file, the code's numbers
        for (Item i : Item.values()) before.put(i, i.get());
        sim.podLeft = 28;
        sim.podAhead = 170;
        parts.floor = sim;
        parts.eye = new HandParts.Eye() {
            @Override public int getReadings() { return ++readings; }
            @Override public int[] getReading() { return new int[]{near, 0, 0, 0}; }
        };
        parts.gate = p -> servo = p;
    }

    @After public void back() {
        for (Item i : Item.values()) i.set(before.get(i));
        CalibrationStore.folder = null;
        OdometryStore.persist = ShooterGainStore.persist = true;
        OdometryStore.checked = checked;
    }

    private void loop(Calibration c, boolean hold, boolean ok, boolean skip, int up, int right) {
        c.update(sim.t, hold, ok, skip, up, right);
        sim.loop();
    }

    private void press(Calibration c, String what) {
        loop(c, false, false, false, 0, 0);
        loop(c, false, what.equals("A"), what.equals("X"), what.equals("up") ? 1 : what.equals("down") ? -1 : 0, what.equals("right") ? 1 : what.equals("left") ? -1 : 0);
    }

    private void holdWhile(Calibration c, String part) {
        loop(c, false, false, false, 0, 0);
        double end = sim.t + 120;
        while (c.getPart() != null && c.getPart().name.equals(part) && c.getPart().getState() == State.OPEN && sim.t < end && !c.getPart().getSays().contains(" in")) loop(c, true, false, false, 0, 0);
    }

    private static Finding find(Calibration c, String name) {
        for (Finding f : c.getFindings()) if (f.name.equals(name)) return f;
        throw new AssertionError("no " + name + " in " + c.getFindings());
    }

    @Test public void theWholeWay() {
        sim.ticks *= 1.03;
        sim.gyro = 1.004;
        Calibration c = new Calibration(parts);
        c.setScalarNow(1.01);
        assertEquals("shooter, flower arms", c.getMissing());
        while (c.getPart().isAlone()) loop(c, true, false, false, 0, 0);
        assertEquals(c.getParts().get(0).getSays(), State.DONE, c.getParts().get(0).getState());

        // still held: what needs a person waits until the trigger was let go
        double was = sim.b[0];
        assertEquals("Pod scale", c.getPart().name);
        for (int i = 0; i < 100; i++) loop(c, true, false, false, 0, 0);
        assertEquals("doesn't move on", was, sim.b[0], 0.005);
        assertFalse(c.isRunning());

        // the tape: 48 in by the pods, really 3 % less
        holdWhile(c, "Pod scale");
        double real = sim.b[0] / 0.0254 - sim.back;
        for (int i = 0; i < 60; i++) loop(c, false, false, false, 0, 0);
        real = sim.b[0] / 0.0254 - sim.back;
        for (int i = 0; i < 40 && dialed(c) - real > 0.5; i++) press(c, "down");
        for (int i = 0; i < 40 && dialed(c) - real > 0.063; i++) press(c, "left");
        for (int i = 0; i < 40 && dialed(c) - real < -0.063; i++) press(c, "right");
        press(c, "A");

        assertEquals("Robot width", c.getPart().name);
        press(c, "A");                                                          // 14.6 is right

        assertEquals("Color sensor", c.getPart().name);
        for (int i = 0; i < 60; i++) loop(c, false, false, false, 0, 0);
        press(c, "A");
        near = 900;
        press(c, "A");                                                          // too soon: not enough readings
        assertEquals("Color sensor", c.getPart().name);
        for (int i = 0; i < 60; i++) loop(c, false, false, false, 0, 0);
        press(c, "A");

        assertEquals("Gate closed", c.getPart().name);
        press(c, "X");
        press(c, "up");
        assertEquals("the servo waits for the trigger", -1, servo, 0);
        loop(c, true, false, false, 0, 0);
        assertEquals("never above 0.25", 0.25, servo, 1e-9);
        press(c, "left");
        press(c, "A");

        assertNull(c.getPart());
        assertTrue(c.isAsking());
        assertFalse("not before the question is answered", c.canSave());
        c.save();
        assertEquals(before.get(Item.TICKS), RobotConstants.ODO_TICKS_PER_MM, 0);
        c.answer(true);
        assertEquals(1.01 / 1.004, find(c, "Gyro").values.get(Item.YAW_SCALAR), 0.0005);
        assertEquals(sim.ticks, find(c, "Pod scale").values.get(Item.TICKS), 0.06);
        assertEquals("in the new mm", 170, find(c, "Pods").values.get(Item.SIDEWAYS_AHEAD), 13);
        assertEquals("Robot size: " + find(c, "Robot size"), 8.5, find(c, "Robot size").values.get(Item.FRONT), 0.3);
        assertFalse("the limit was good", find(c, "Color sensor").isTaken());
        assertEquals(0.24, find(c, "Servo").values.get(Item.GATE_OPEN), 1e-9);

        // the gyro's line is left out
        c.moveCursor(1);
        c.toggle();
        c.save();
        assertTrue(c.getMessage(), c.getMessage().startsWith("SAVED"));
        assertTrue(Double.isNaN(RobotConstants.ODO_YAW_SCALAR));
        assertEquals(0.24, RobotConstants.BALLIN_OPEN, 1e-9);
        assertEquals(sim.ticks, RobotConstants.ODO_TICKS_PER_MM, 0.06);
        assertTrue(OdometryStore.checked);
        c.undo();
        assertEquals(before.get(Item.GATE_OPEN), RobotConstants.BALLIN_OPEN, 0);
    }

    private static double dialed(Calibration c) { return ((HandParts.Dial) c.getPart()).value; }

    /** The Pinpoint upside down and the motors mirrored: it looks right to the robot. Only the driver sees it. */
    @Test public void mirroredIsAsked() {
        sim.gyro = -1;
        sim.plug = new int[]{2, 3, 0, 1};
        Calibration c = new Calibration(parts);
        while (c.getPart() != null) if (c.getPart().isAlone()) loop(c, true, false, false, 0, 0); else press(c, "X");
        assertTrue(c.isAsking());
        c.answer(false);
        assertFalse(c.canSave());
        assertTrue(find(c, "Pods").note, find(c, "Pods").note.contains("upside down"));
    }

    @Test public void aFailedPartChangesNothingAndTheTapeWaitsForTheGyro() {
        sim.gyro = -1;
        Calibration c = new Calibration(parts);
        while (c.getPart().isAlone()) loop(c, true, false, false, 0, 0);
        double was = sim.b[0];
        loop(c, false, false, false, 0, 0);
        for (int i = 0; i < 20 && c.getPart().name.equals("Pod scale"); i++) loop(c, true, false, false, 0, 0);
        assertEquals("a gyro the wrong way round would turn it in circles", State.FAILED, c.getParts().get(1).getState());
        assertEquals(was, sim.b[0], 0.005);
        while (c.getPart() != null) press(c, "X");
        assertFalse(c.isAsking());
        assertFalse(c.canSave());
        assertTrue(find(c, "Odometry NOT MEASURED").note.contains("upside down"));
    }

    // ------------------------------------------------------------------ the files

    private void write(String name, String text) throws IOException { Files.write(new File(folder.getRoot(), name).toPath(), text.getBytes("UTF-8")); }
    private String read(String name) throws IOException { return new String(Files.readAllBytes(new File(folder.getRoot(), name).toPath()), "UTF-8"); }

    private static Map<Item, Double> one(Item i, double v) {
        Map<Item, Double> m = new EnumMap<>(Item.class);
        m.put(i, v);
        return m;
    }

    @Test public void savedNumbersComeBackAndUndoGoesBothWays() {
        assertFalse(CalibrationStore.canUndo());
        assertTrue(CalibrationStore.save(one(Item.BALL_IN, 2.4), false).startsWith("SAVED"));
        RobotConstants.COLOR_BALL_IN = 9;
        CalibrationStore.load();
        assertEquals(2.4, RobotConstants.COLOR_BALL_IN, 0);
        assertTrue(CalibrationStore.describe(), CalibrationStore.describe().contains("2.40 in"));

        assertTrue(CalibrationStore.canUndo());
        assertTrue(CalibrationStore.undo().startsWith("PUT BACK"));
        assertEquals(before.get(Item.BALL_IN), RobotConstants.COLOR_BALL_IN, 0);
        assertEquals("the code's number counts again, whatever it is by then", "", CalibrationStore.describe());
        CalibrationStore.undo();
        assertEquals(2.4, RobotConstants.COLOR_BALL_IN, 0);

        CalibrationStore.save(one(Item.BALL_IN, 2.6), false);
        CalibrationStore.undo();
        assertEquals("the one from before the last save", 2.4, RobotConstants.COLOR_BALL_IN, 0);
        CalibrationStore.load();
        assertEquals(2.4, RobotConstants.COLOR_BALL_IN, 0);
    }

    /** Days later: only what the calibration changed goes back, not what was learned or set up since. */
    @Test public void undoLeavesEverythingElseAlone() {
        double trim = RobotConstants.POLLEN_TRIM_RPM[1], kp = RobotConstants.SHOOTER_KP, ks = RobotConstants.SHOOTER_KS;
        double kf = RobotConstants.SHOOTER_KF, ki = RobotConstants.SHOOTER_KI, kd = RobotConstants.SHOOTER_KD;
        boolean setUp = OdometryStore.setUp;
        try {
            OdometryStore.setUp = false;                                        // nobody measured the pods yet
            Map<Item, Double> m = one(Item.MODEL_A, 13000);
            m.put(Item.MODEL_B, 2700.0);
            m.put(Item.MODEL_C, 100.0);
            m.put(Item.FORWARD_SIGN, -1.0);
            m.put(Item.FORWARD_LEFT, 55.0);
            CalibrationStore.save(m, true);
            assertTrue(OdometryStore.setUp && OdometryStore.checked);
            assertNotEquals("the fixed gains follow the model", kp, RobotConstants.SHOOTER_KP, 1e-9);
            double gain = RobotConstants.SHOOTER_KP;
            RobotConstants.POLLEN_TRIM_RPM[1] = 125;                            // gamepad 2's reports
            RobotConstants.ODO_SIDEWAYS_AHEAD_MM = 150;
            RobotConstants.COLOR_BALL_IN = before.get(Item.BALL_IN);

            assertTrue(CalibrationStore.undo().startsWith("PUT BACK"));
            assertEquals(before.get(Item.MODEL_A), RobotConstants.MODEL_A, 0);
            assertEquals(kp, RobotConstants.SHOOTER_KP, 0);
            assertEquals(ks, RobotConstants.SHOOTER_KS, 0);
            assertEquals(before.get(Item.FORWARD_LEFT), RobotConstants.ODO_FORWARD_LEFT_MM, 0);
            assertFalse("not set up before, so not now", OdometryStore.setUp || OdometryStore.checked);
            assertEquals("learned since", 125, RobotConstants.POLLEN_TRIM_RPM[1], 0);
            assertEquals("not the calibration's", 150, RobotConstants.ODO_SIDEWAYS_AHEAD_MM, 0);

            CalibrationStore.undo();
            assertEquals(13000, RobotConstants.MODEL_A, 0);
            assertEquals(gain, RobotConstants.SHOOTER_KP, 0);
            assertTrue(OdometryStore.setUp && OdometryStore.checked);
        } finally {
            RobotConstants.POLLEN_TRIM_RPM[1] = trim;
            RobotConstants.SHOOTER_KP = kp;
            RobotConstants.SHOOTER_KS = ks;
            RobotConstants.SHOOTER_KF = kf;
            RobotConstants.SHOOTER_KI = ki;
            RobotConstants.SHOOTER_KD = kd;
            OdometryStore.setUp = setUp;
        }
    }

    @Test public void onlyTheGyrosScaleDoesntCountAsASetup() {
        boolean setUp = OdometryStore.setUp;
        OdometryStore.setUp = false;
        CalibrationStore.save(one(Item.YAW_SCALAR, 1.004), true);
        assertFalse("nobody measured the pods", OdometryStore.setUp || OdometryStore.checked);
        assertTrue(CalibrationStore.undo(), Double.isNaN(RobotConstants.ODO_YAW_SCALAR));
        OdometryStore.setUp = setUp;
    }

    @Test public void aBrokenUndoFileChangesNothing() throws IOException {
        CalibrationStore.save(one(Item.BALL_IN, 2.4), false);
        write("33541_before_calibration.txt", "gateOpen=0.2\ncolorBallIn=2.x\n");
        assertTrue(CalibrationStore.undo().startsWith("NOT PUT BACK"));
        assertEquals(2.4, RobotConstants.COLOR_BALL_IN, 0);
        assertEquals(before.get(Item.GATE_OPEN), RobotConstants.BALLIN_OPEN, 0);
    }

    /** The team changes the number in RobotConstants.java after a calibration: their number counts. */
    @Test public void aNewNumberInTheCodeWins() throws IOException {
        CalibrationStore.save(one(Item.GATE_OPEN, 0.24), false);
        String file = read("33541_calibration.txt");
        assertTrue(file, file.contains("gateOpen=0.24;" + Item.GATE_OPEN.code));
        write("33541_calibration.txt", file.replace(";" + Item.GATE_OPEN.code, ";0.19"));     // it was 0.19 in the code then
        CalibrationStore.load();
        assertEquals(Item.GATE_OPEN.code, RobotConstants.BALLIN_OPEN, 0);
        assertTrue(CalibrationStore.describe(), CalibrationStore.describe().contains("changed in the code since"));
    }

    @Test public void nonsenseIsNeverSavedOrLoaded() throws IOException {
        assertTrue(CalibrationStore.save(one(Item.GATE_OPEN, 0.4), false).startsWith("NOT SAVED"));
        assertEquals(before.get(Item.GATE_OPEN), RobotConstants.BALLIN_OPEN, 0);
        assertTrue(CalibrationStore.save(one(Item.TICKS, Double.NaN), false).startsWith("NOT SAVED"));
        write("33541_calibration.txt", "gateOpen=0.9;" + Item.GATE_OPEN.code + "\nhello\ncolorBallIn=x;3.0\n\u0000\u0000=;\nrobotFrontIn=8.8;" + Item.FRONT.code + "\n");
        CalibrationStore.load();
        assertEquals(before.get(Item.GATE_OPEN), RobotConstants.BALLIN_OPEN, 0);
        assertEquals(before.get(Item.BALL_IN), RobotConstants.COLOR_BALL_IN, 0);
        assertEquals(8.8, RobotConstants.ROBOT_FRONT_IN, 0);
    }

    /** Every number of the code is inside its own limits, and no two share a name in the file. */
    @Test public void theCodesNumbersAreBelievable() {
        List<String> keys = new ArrayList<>();
        for (Item i : Item.values()) {
            assertFalse(i.key, keys.contains(i.key));
            keys.add(i.key);
            if (i != Item.YAW_SCALAR && i.home != Item.Home.SHOOTER) assertTrue(i.key + " " + i.get(), i.isBelievable(i.get()));
        }
    }

    // ------------------------------------------------------------------ the supply's timing

    @Test public void readsTheSupplysTravelFromALog() throws IOException {
        StringBuilder log = new StringBuilder("t,stage,power,volts,rpm,target,feeding,burst,hits,exit,aim,dist,gap,supply,supply_power\n");
        double[] want = {0.080, 0.075, 0.060, 0.070};
        org.firstinspires.ftc.teamcode.control.FeedMotor motor = new org.firstinspires.ftc.teamcode.control.FeedMotor();
        double t = 0;
        for (int burst = 1; burst <= 5; burst++) {
            int left = burst == 3 ? 3 : 4;                                      // the third one has only 3 pollen
            for (double end = t + 0.5; t < end; t += 0.01) row(log, motor, t, 0, burst, 0);
            double from = motor.getMoved();
            List<Double> touched = new ArrayList<>();
            for (double end = t + 1; t < end; t += 0.01) {
                int seen = 0;
                for (double at : touched) if (t - at >= RobotConstants.POLLEN_SEEN_S) seen++;
                row(log, motor, t, 1, burst, seen);
                if (touched.size() < left && motor.getMoved() - from >= want[touched.size()]) {
                    from = motor.getMoved();
                    touched.add(t);
                }
            }
        }
        List<double[]> bursts = SupplyTiming.fromLog(new BufferedReader(new StringReader(log.toString())));
        assertEquals("only the full ones", 4, bursts.size());
        assertArrayEquals(want, SupplyTiming.middle(bursts), 0.012);
    }

    private static void row(StringBuilder log, org.firstinspires.ftc.teamcode.control.FeedMotor motor, double t, int feeding, int burst, int hits) {
        motor.update(t, feeding, 12.5);
        log.append(String.format(java.util.Locale.US, "%.4f,X,1,12.5,4500,4500,%d,%d,%d,0,0,0,0,0,%d%n", t, feeding, burst, hits, feeding));
    }
}
