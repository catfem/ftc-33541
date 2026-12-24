package org.firstinspires.ftc.teamcode.pit;

/**
 * One thing the Pit Check looks at. No hardware in here: the OpMode hands in what to move and what to read, so it is tested on the
 * computer. {@link PitCheck} calls it.
 */
public abstract class PitStep {

    public enum Mark {
        OPEN("-"), PASS("PASS"), FAIL("FAIL"), SKIPPED("skipped");

        public final String word;

        Mark(String word) { this.word = word; }
    }

    public final String name;
    /** What the team does now. */
    public final String task;
    /** What only a person can see ("Did it turn forward, then back?"), or null: the robot can tell by itself. */
    public final String eyes;
    /** It moves something: only while the button is held. */
    public final boolean moves;

    Mark mark = Mark.OPEN;
    String measured = "";
    /** A person went on without it: not done (one that has nothing to check skips itself). */
    boolean leftOut = false;

    protected PitStep(String name, String task, String eyes, boolean moves) {
        this.name = name;
        this.task = task;
        this.eyes = eyes;
        this.moves = moves;
    }

    /** The button went down; or, for one that moves nothing, it came up on the screen. */
    protected abstract void begin(double t);

    /**
     * Every loop after begin(), for one that moves only while the button is held.
     * @return it has measured enough: it stops, also when the button is still held
     */
    protected abstract boolean run(double t);

    /** Let go, done, or another step: everything off. */
    protected void end() { }

    /** Why a person may have said no, from what was measured; "" = no idea. */
    protected String hint() { return ""; }

    protected final boolean pass(String measured) { return set(Mark.PASS, measured); }
    protected final boolean fail(String measured) { return set(Mark.FAIL, measured); }
    protected final boolean skip(String measured) { return set(Mark.SKIPPED, measured); }
    /** What it reads right now. */
    protected final void show(String measured) { this.measured = measured; }

    private boolean set(Mark mark, String measured) {
        leftOut = false;
        this.mark = mark;
        this.measured = measured;
        return true;
    }

    public final Mark getMark() { return mark; }
    public final String getMeasured() { return measured; }

    /** For the list on the Driver Station and in the file. */
    @Override public final String toString() { return mark.word + "  " + name + (measured.isEmpty() ? "" : ": " + measured); }
}
