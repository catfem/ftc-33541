package org.firstinspires.ftc.teamcode.calib;

import java.util.Locale;

/**
 * One thing Auto Calibrate measures. No hardware in here: the OpMode hands in what to read and what to move, so it is tested on the
 * computer. {@link Calibration} calls it.
 */
public abstract class Part {

    public enum State {
        OPEN("-"), DONE("done"), FAILED("FAILED"), SKIPPED("skipped");

        public final String word;

        State(String word) { this.word = word; }
    }

    public final String name;
    /** What a person has to do for it; "" = nothing, the robot does it alone. */
    public final String task;

    State state = State.OPEN;
    private String says = "";

    protected Part(String name, String task) {
        this.name = name;
        this.task = task;
    }

    /** Every loop while the trigger is held. @return it is over (measured, or failed) */
    protected abstract boolean run(double t);

    /** Every loop while the trigger is not held: everything off. */
    protected void rest(double t) { }

    /** The dpad was pressed: up (+1) / down (-1), right (+1) / left (-1). */
    protected void dial(int up, int right) { }

    /** A was pressed: what is on the screen is right. @return it is over */
    protected boolean accept() { return false; }

    protected final boolean done(String says) { return set(State.DONE, says); }
    protected final boolean fail(String why) { return set(State.FAILED, why); }
    /** What it does or reads right now. */
    protected final void show(String says) { this.says = says; }

    private boolean set(State state, String says) {
        this.state = state;
        this.says = says;
        return true;
    }

    public final boolean isAlone() { return task.isEmpty(); }
    public final State getState() { return state; }
    public final String getSays() { return says; }

    static String say(String format, Object... args) { return String.format(Locale.US, format, args); }
}
