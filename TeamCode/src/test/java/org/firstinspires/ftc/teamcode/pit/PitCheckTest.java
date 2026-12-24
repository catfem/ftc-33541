package org.firstinspires.ftc.teamcode.pit;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.pit.PitStep.Mark;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/** The Pit Check: nothing moves without the button, nothing passes unmeasured, and what each fault is called. */
public class PitCheckTest {

    private static final double DT = 0.02;

    private double t = 100;
    private PitCheck check;

    // ------------------------------------------------------------------ the robot

    /** A motor that follows its power at once. */
    private static class Motor {
        double power = 0, amps = 0.8, rpmPerPower = 950;
        int starts = 0;

        void set(double p) { if (p != 0 && power == 0) starts++; power = p; }
        double amps() { return Math.abs(power) > 0 ? amps : 0; }
        double rpm() { return power * rpmPerPower; }
    }

    private static PitSteps.Turn wheel(String name, Motor m) {
        return new PitSteps.Turn(name, "hold", "Did it turn?", PIT_DRIVE_POWER, m::set, m::amps, null, 0);
    }

    private static PitSteps.Turn supply(Motor m) {
        return new PitSteps.Turn("Supply", "hold", null, PIT_SUPPLY_POWER, m::set, m::amps, m::rpm, PIT_SUPPLY_MIN_RPM);
    }

    /** Gets to its speed in about `seconds`, at most `most` rpm. */
    private static class Wheel implements PitSteps.Flywheel {
        double rpm = 0, wanted = 0, seconds = 0.38, most = 6000, drop = 1.1;
        boolean encoder = true;

        @Override public void spin(double rpm) { wanted = rpm; }
        void step() { rpm = wanted == 0 ? rpm * 0.99 : Math.min(Math.min(most, wanted), rpm + PIT_SHOOTER_RPM / seconds * DT); }
        @Override public double getRpm() { return encoder ? rpm : 0; }
        @Override public double getPower() { return wanted > 0 ? 0.6 : 0; }
        double volts() { return 12.9 - (wanted > 0 && rpm < wanted * 0.95 ? drop : 0.1); }
    }

    private static class Pods implements PitSteps.Odometry {
        double x = 0, y = 0, h = 0;
        String status = "READY";
        boolean answers = true;
        int resets = 0;

        @Override public void reset() { resets++; x = y = 0; }
        @Override public boolean read() { return answers; }
        @Override public String getStatus() { return status; }
        @Override public double getX() { return x; }
        @Override public double getY() { return y; }
        @Override public double getHeading() { return h; }
    }

    // ------------------------------------------------------------------ the team

    private Runnable each = () -> { };

    private void loop(boolean hold, boolean yes, boolean no, boolean next, boolean back, boolean again) {
        each.run();
        check.update(t, hold, yes, no, next, back, again);
        t += DT;
    }

    private void pause(double s) { for (double end = t + s; t < end; ) loop(false, false, false, false, false, false); }
    private void hold(double s) { for (double end = t + s; t < end; ) loop(true, false, false, false, false, false); }
    private void yes()   { loop(false, true, false, false, false, false); pause(0.05); }
    private void no()    { loop(false, false, true, false, false, false); pause(0.05); }
    private void next()  { loop(false, false, false, true, false, false); pause(0.05); }
    private void back()  { loop(false, false, false, false, true, false); pause(0.05); }
    private void again() { loop(false, false, false, false, false, true); pause(0.05); }

    private PitStep start(PitStep... steps) {
        check = new PitCheck(Arrays.asList(steps));
        pause(0.05);
        return steps[0];
    }

    private static void says(PitStep step, Mark mark, String text) {
        assertEquals(step.toString(), mark, step.getMark());
        assertTrue(step.toString(), step.getMeasured().contains(text));
    }

    // ------------------------------------------------------------------ what moves

    @Test
    public void movesOnlyWhileHeld() {
        Motor lf = new Motor(), rf = new Motor();
        PitStep step = start(wheel("LF", lf), wheel("RF", rf));
        pause(3);
        assertEquals("nothing without the button", 0, lf.starts);
        hold(0.3);
        assertEquals(PIT_DRIVE_POWER, lf.power, 0);
        pause(DT);
        assertEquals("let go = off", 0, lf.power, 0);
        yes();
        assertEquals("not measured to its end: no yes", Mark.OPEN, step.getMark());
        assertEquals(1, check.getNumber());
        assertTrue(check.getPrompt(), check.getPrompt().contains("too early"));

        hold(10);
        assertEquals("it stops by itself, and holding on doesn't start it again", 3, lf.starts);     // 0.3 s, forward, back
        assertEquals(0, lf.power, 0);
        assertTrue(check.isAsking());
        loop(true, true, false, false, false, false);
        assertEquals(Mark.PASS, step.getMark());
        assertEquals(2, check.getNumber());
        hold(3);
        assertEquals("still held from before: the next wheel stands", 0, rf.starts);
        pause(DT);
        hold(0.3);
        assertEquals(PIT_DRIVE_POWER, rf.power, 0);
        assertEquals("only one at a time", 0, lf.power, 0);
        check.stop();
        assertEquals("STOP", 0, rf.power, 0);
    }

    @Test
    public void skippingWhileItRunsStopsIt() {
        Motor lf = new Motor(), rf = new Motor();
        PitStep step = start(wheel("LF", lf), wheel("RF", rf));
        hold(0.3);
        loop(true, false, false, true, false, false);
        assertEquals(0, lf.power, 0);
        assertEquals(Mark.SKIPPED, step.getMark());
        hold(1);
        assertEquals(0, rf.starts);
    }

    @Test
    public void buttonsHeldAtStartAreNoPress() {
        Motor lf = new Motor();
        check = new PitCheck(Collections.singletonList(wheel("LF", lf)));
        for (int i = 0; i < 100; i++) loop(true, true, true, true, true, true);
        assertEquals(1, check.getNumber());
        assertEquals(0, lf.starts);
    }

    @Test
    public void nothingMovesForEver() {
        boolean[] on = {false};
        PitStep never = new PitStep("Never", "", null, true) {
            @Override protected void begin(double t) { on[0] = true; }
            @Override protected boolean run(double t) { return false; }
            @Override protected void end() { on[0] = false; }
        };
        start(never);
        hold(PitCheck.LONGEST_S + 0.2);
        assertFalse(on[0]);
        assertEquals(Mark.FAIL, never.getMark());
    }

    // ------------------------------------------------------------------ what each fault is called

    @Test
    public void motorFaults() {
        Motor m = new Motor();
        PitStep s = start(supply(m));
        hold(4);
        says(s, Mark.PASS, "570 / -570 rpm");

        m.rpmPerPower = 0;
        s = start(supply(m));
        hold(4);
        says(s, Mark.FAIL, "encoder cable");

        m.amps = 0;
        s = start(supply(m));
        hold(4);
        says(s, Mark.FAIL, "no current");

        m.amps = 1;
        m.rpmPerPower = -950;
        s = start(supply(m));
        hold(4);
        says(s, Mark.FAIL, "counts backward");

        Motor dead = new Motor();
        dead.amps = 0;
        s = start(wheel("LB", dead));
        hold(4);
        assertEquals("only a person sees a wheel turn", Mark.OPEN, s.getMark());
        no();
        says(s, Mark.FAIL, "no current");
        assertEquals("it stays there to be read", 1, check.getNumber());
        no();
        assertEquals("said once", s.getMeasured().indexOf("no current"), s.getMeasured().lastIndexOf("no current"));
        dead.amps = 0.8;
        hold(4);
        yes();
        assertEquals("repaired and done again", Mark.PASS, s.getMark());
        assertTrue(check.isDone());
    }

    @Test
    public void aWheelThatStandsOut() {
        List<PitSteps.Turn> wheels = new ArrayList<>();
        Motor[] m = {new Motor(), new Motor(), new Motor(), new Motor()};
        String[] names = {"LF", "RF", "LB", "RB"};
        for (int i = 0; i < 4; i++) wheels.add(wheel(names[i], m[i]));
        m[2].amps = 1.7;
        check = new PitCheck(new ArrayList<PitStep>(wheels));
        pause(0.05);
        for (int i = 0; i < 4; i++) {
            assertEquals("not before all four", "", PitSteps.compare(wheels));
            hold(4);
            yes();
        }
        assertTrue(PitSteps.compare(wheels), PitSteps.compare(wheels).startsWith("LB takes 2.1 x"));
        m[2].amps = 0.9;
        check = new PitCheck(new ArrayList<PitStep>(wheels));
        pause(0.05);
        for (int i = 0; i < 4; i++) { hold(4); yes(); }
        assertEquals("", PitSteps.compare(wheels));
    }

    private PitSteps.SpinUp spin(Wheel w) {
        PitSteps.SpinUp s = new PitSteps.SpinUp(w, w::volts);
        each = w::step;
        start(s, PitSteps.batteryLoad(s));
        return s;
    }

    @Test
    public void shooter() {
        Wheel w = new Wheel();
        PitStep s = spin(w);
        hold(1.5);
        says(s, Mark.PASS, "3000 rpm after 0.3");
        assertEquals("off as soon as it is measured", 0, w.wanted, 0);
        pause(3);
        says(check.getSteps().get(1), Mark.PASS, "12.8 V, 1.0 V less");
        assertTrue(check.getResult(), check.isDone() && check.getResult().equals("READY: 2 passed"));

        w = new Wheel();
        w.drop = 2.2;
        spin(w);
        hold(1.5);
        pause(0.05);
        next();
        says(check.getSteps().get(1), Mark.FAIL, "another battery");

        w = new Wheel();
        w.encoder = false;                                   // 12 times in the logs of 22 Dec
        s = spin(w);
        hold(1.1);
        says(s, Mark.FAIL, "encoder cable");
        assertEquals("not to full power for 6 s", 0, w.wanted, 0);
        next();
        says(check.getSteps().get(1), Mark.SKIPPED, "only after the shooter");

        w = new Wheel();
        w.seconds = 2.2;
        s = spin(w);
        hold(4);
        says(s, Mark.FAIL, "slow");

        w = new Wheel();
        w.most = 2500;
        s = spin(w);
        hold(5);
        says(s, Mark.FAIL, "only 2500 rpm");
    }

    @Test
    public void battery() {
        double[] v = {12.9};
        PitStep s = start(PitSteps.battery(() -> v[0]));
        pause(1);
        says(s, Mark.PASS, "12.90 V");
        v[0] = 12.1;
        s = start(PitSteps.battery(() -> v[0]), PitSteps.battery(() -> v[0]));
        pause(10);
        says(s, Mark.FAIL, "a match needs 12.4 V");
        assertEquals("a FAIL stays on the screen", 1, check.getNumber());
        v[0] = 13;
        again();
        pause(5);
        assertEquals("changed: Y measures again, and it goes on by itself", Mark.PASS, s.getMark());
        assertTrue(check.isDone());
    }

    @Test
    public void configuration() {
        says(done(PitSteps.names(new ArrayList<>(), 13)), Mark.PASS, "all 13");
        says(done(PitSteps.names(Arrays.asList("LF", "rgb"), 13)), Mark.FAIL, "missing: LF rgb");
        says(done(PitSteps.names(Arrays.asList("a", "b", "c", "d", "e", "f", "g"), 13)), Mark.FAIL, "right configuration");
        says(done(PitSteps.missing("Limelight", "limelight", true)), Mark.SKIPPED, "not needed");
        says(done(PitSteps.missing("Gate", "ballin", false)), Mark.FAIL, "\"ballin\" is not");
    }

    private PitStep done(PitStep s) {
        start(s);
        pause(0.1);
        return s;
    }

    // ------------------------------------------------------------------ the sensors

    @Test
    public void pinpoint() {
        Pods p = new Pods();
        PitStep s = start(PitSteps.gyro(p, true, true));
        pause(4);
        says(s, Mark.PASS, "0.00 deg");
        assertEquals("the gyro calibrates once", 1, p.resets);

        s = start(PitSteps.gyro(p, true, true));
        each = () -> p.h += Math.toRadians(0.2) * DT;        // 0.6 deg in 3 s
        pause(4);
        says(s, Mark.FAIL, "was the robot touched");
        each = () -> { };

        s = start(PitSteps.gyro(p, false, false));
        pause(4);
        says(s, Mark.FAIL, "no Odometry Setup");

        p.status = "FAULT_X_POD_NOT_DETECTED";
        s = start(PitSteps.gyro(p, true, true));
        pause(4);
        says(s, Mark.FAIL, "FAULT_X_POD_NOT_DETECTED");
    }

    /** Pushes the robot this far (in) along its own forward or left. */
    private void push(Pods p, double forward, double left) {
        for (int i = 0; i < 50; i++) {
            p.x += (forward * Math.cos(p.h) - left * Math.sin(p.h)) / 50;
            p.y += (forward * Math.sin(p.h) + left * Math.cos(p.h)) / 50;
            loop(false, false, false, false, false, false);
        }
    }

    @Test
    public void pods() {
        Pods p = new Pods();
        p.h = 2;                                             // it was turned since the reset
        PitStep s = start(PitSteps.pod("Forward pod", "forward", "backward", false, p));
        push(p, 6, 0.3);
        assertEquals(Mark.OPEN, s.getMark());
        push(p, -6, 0.3);
        says(s, Mark.PASS, "in forward");

        s = start(PitSteps.pod("Sideways pod", "left", "right", true, p));
        push(p, 5, 0);
        assertEquals("forward is not its way", Mark.OPEN, s.getMark());
        push(p, 0, 5);
        push(p, 0, -5);
        assertEquals(Mark.PASS, s.getMark());

        s = start(PitSteps.pod("Forward pod", "forward", "backward", false, p));
        push(p, 6, 0);
        push(p, 0, 0);                                       // pushed back, and it counts nothing
        no();
        says(s, Mark.FAIL, "it doesn't count backward");

        s = start(PitSteps.pod("Forward pod", "forward", "backward", false, p));
        push(p, -5, 0);
        says(s, Mark.FAIL, "wrong way");

        s = start(PitSteps.pod("Forward pod", "forward", "backward", false, p));
        double x = p.x;
        int[] n = {0};
        each = () -> p.x = x + (n[0]++ % 2) * 0.004;         // stands still, the count flickers
        pause(60);
        no();
        says(s, Mark.FAIL, "it counts nothing");
        each = () -> { };

        p.answers = false;
        s = start(PitSteps.pod("Forward pod", "forward", "backward", false, p));
        pause(3);
        says(s, Mark.FAIL, "doesn't answer");
    }

    @Test
    public void colorSensor() {
        int[] reading = {40, 100, 150, 40};
        int[] n = {0};
        boolean[] answers = {true};
        PitSteps.Eye eye = new PitSteps.Eye() {
            @Override public int getReadings() { return answers[0] ? ++n[0] : n[0]; }
            @Override public int[] getReading() { return reading.clone(); }
        };
        PitStep s = start(PitSteps.colorSensor(eye));
        pause(20);
        says(s, Mark.OPEN, "sees nothing");
        set(reading, 700, 560, 230, 110);
        pause(1);
        says(s, Mark.OPEN, "RED");
        set(reading, 700, 361, 524, 113);
        pause(0.2);
        assertEquals("not a flash of it", Mark.OPEN, s.getMark());
        pause(0.2);
        says(s, Mark.PASS, "pollen");

        answers[0] = false;
        s = start(PitSteps.colorSensor(eye));
        pause(3);
        says(s, Mark.FAIL, "doesn't answer");
    }

    private static void set(int[] to, int... from) { System.arraycopy(from, 0, to, 0, 4); }

    @Test
    public void camera() {
        double[][] status = {null};
        PitStep s = start(PitSteps.camera(() -> status[0]));
        pause(3);
        assertEquals("it may still wake up", Mark.OPEN, s.getMark());
        status[0] = new double[]{56, 1, 0};
        pause(1);
        assertEquals("still resting", Mark.OPEN, s.getMark());
        status[0] = new double[]{56, 90, 2};
        pause(0.1);
        says(s, Mark.PASS, "56 C, 90 pictures/s, 2 tags");

        status[0] = new double[]{82, 90, 0};
        s = start(PitSteps.camera(() -> status[0]));
        pause(0.1);
        says(s, Mark.FAIL, "too hot");

        status[0] = null;
        s = start(PitSteps.camera(() -> status[0]));
        pause(PIT_CAMERA_S + 0.2);
        says(s, Mark.FAIL, "blue port");
    }

    // ------------------------------------------------------------------ all of it

    @Test
    public void aWholeCheck() {
        Wheel w = new Wheel();
        Motor m = new Motor();
        Pods p = new Pods();
        boolean[] open = {false};
        String[] color = {""};
        PitSteps.SpinUp spinUp = new PitSteps.SpinUp(w, w::volts);
        List<PitStep> steps = Arrays.asList(PitSteps.battery(w::volts), PitSteps.light(c -> color[0] = c),
                PitSteps.servo("Gate", "hold", "Did it open?", o -> open[0] = o), wheel("LF", m), supply(m), spinUp, PitSteps.batteryLoad(spinUp),
                PitSteps.pod("Forward pod", "forward", "backward", false, p));
        check = new PitCheck(steps);
        each = w::step;
        pause(3);
        assertEquals("the battery passed, the light asks", 2, check.getNumber());
        assertFalse(color[0].isEmpty());
        assertTrue(check.isAsking());
        yes();
        hold(0.5);
        assertTrue(open[0]);
        hold(2);
        assertFalse("closed again", open[0]);
        pause(0.1);
        yes();
        hold(3);
        pause(0.1);
        yes();
        hold(3);
        pause(1.5);
        hold(1.5);
        pause(3);
        assertEquals(steps.size(), check.getNumber());
        no();
        next();
        assertTrue(check.isDone());
        assertNull(check.getStep());
        assertEquals("1 FAILED", check.getResult());
        assertTrue(check.toCsv(), check.toCsv().contains("Forward pod,FAIL,"));
        assertEquals("one line each and the title", steps.size() + 1, check.toCsv().split("\n").length);
        for (String line : check.toCsv().split("\n")) assertEquals(line, 3, line.split(",", -1).length);

        again();                                             // Y: back to the one that failed
        assertEquals(steps.size(), check.getNumber());
        again();
        push(p, 6, 0);
        push(p, -6, 0);
        pause(2);
        assertEquals("READY: 8 passed", check.getResult());
        back();
        assertEquals(steps.size(), check.getNumber());
        pause(5);
        assertEquals("looked at again, it stays there", steps.size(), check.getNumber());
    }

    @Test
    public void notDoneIsNotReady() {
        start(wheel("LF", new Motor()), wheel("RF", new Motor()));
        assertEquals("NOT DONE: 0 passed, 2 not done", check.getResult());
        next();
        next();
        assertEquals("NOT DONE: 0 passed, 2 skipped", check.getResult());
    }

    @Test
    public void whatIsNotFittedDoesNotCount() {
        start(PitSteps.missing("Limelight", "limelight", true), PitSteps.missing("Light", "rgb", true));
        next();
        next();
        assertTrue(check.isDone());
        assertEquals("READY: 0 passed, 2 skipped", check.getResult());
    }
}
