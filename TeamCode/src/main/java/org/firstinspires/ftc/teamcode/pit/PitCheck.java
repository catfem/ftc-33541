package org.firstinspires.ftc.teamcode.pit;

import org.firstinspires.ftc.teamcode.pit.PitStep.Mark;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Goes through the steps of the Pit Check, one at a time (opmodes/PitCheck33541).
 *
 *  - Something moves only while `hold` is held, and only after it was let go since the step before: holding on never starts the next one.
 *  - A step the robot can judge by itself passes or fails by itself, and after a PASS the next one comes up. Where only a person can see
 *    it (a wheel turns the right way), it asks.
 *  - Nothing passes unmeasured: "yes" counts only after it has run to its end.
 */
public final class PitCheck {

    /** So long (s) a PASS stays on the screen, and so long one step may move at most. */
    static final double SHOW_S = 1.2, LONGEST_S = 6;

    private final List<PitStep> steps;
    private int at = -1;
    private boolean running = false, armed = false, measuredOnce = false, tooEarly = false;
    private double startT, passT = Double.NaN;
    private boolean yesWas = true, noWas = true, nextWas = true, backWas = true, againWas = true;   // held at START: not a press

    public PitCheck(List<PitStep> steps) { this.steps = Collections.unmodifiableList(new ArrayList<>(steps)); }

    /** Every loop after START, with the buttons as they are now and the time (s). */
    public void update(double t, boolean hold, boolean yes, boolean no, boolean next, boolean back, boolean again) {
        boolean yesNow = yes && !yesWas, noNow = no && !noWas, nextNow = next && !nextWas, backNow = back && !backWas, againNow = again && !againWas;
        yesWas = yes; noWas = no; nextWas = next; backWas = back; againWas = again;
        if (at < 0) go(0, t);
        if (!hold) armed = true;

        PitStep step = getStep();
        if (step == null) {                                              // the result
            if (backNow) go(steps.size() - 1, t);
            else if (againNow && firstNotPassed() >= 0) go(firstNotPassed(), t);
            return;
        }

        if (step.moves) move(step, t, hold);
        else if (step.mark == Mark.OPEN) step.run(t);
        if (step.mark == Mark.PASS && !Double.isNaN(startT) && Double.isNaN(passT)) passT = t;

        if (backNow) {
            go(Math.max(0, at - 1), t);
        } else if (nextNow) {
            if (step.mark == Mark.OPEN) {
                step.skip(step.measured);
                step.leftOut = true;
            }
            go(at + 1, t);
        } else if (againNow && !step.moves) {
            step.mark = Mark.OPEN;
            begin(step, t);
        } else if (noNow && step.mark != Mark.FAIL) {
            stop();
            String hint = step.hint();
            step.fail(step.measured + (hint.isEmpty() ? "" : (step.measured.isEmpty() ? "" : " | ") + hint));
            passT = Double.NaN;
        } else if (yesNow && isAsking()) {
            step.pass(step.measured);
            go(at + 1, t);
        } else if (yesNow && step.mark != Mark.OPEN || t - passT > SHOW_S) {
            go(at + 1, t);
        }
    }

    private void move(PitStep step, double t, boolean hold) {
        if (hold && armed && !running) {
            armed = false;
            running = true;
            tooEarly = measuredOnce = false;
            step.mark = Mark.OPEN;
            step.measured = "";
            begin(step, t);
        }
        if (!running) return;
        if (!hold) {
            stop();
            tooEarly = true;
        } else if (step.run(t)) {
            stop();
            measuredOnce = true;
            if (step.eyes != null && step.mark == Mark.PASS) step.mark = Mark.OPEN;     // a person has the last word
        } else if (t - startT > LONGEST_S) {
            stop();
            step.fail("not done after " + (int) LONGEST_S + " s");
        }
    }

    private void begin(PitStep step, double t) {
        startT = t;
        passT = Double.NaN;
        step.begin(t);
    }

    private void go(int to, double t) {
        stop();
        at = Math.min(to, steps.size());
        armed = measuredOnce = tooEarly = false;
        startT = passT = Double.NaN;
        PitStep step = getStep();
        if (step != null && !step.moves && step.mark == Mark.OPEN) begin(step, t);
    }

    /** Everything off: let go, another step, or the OpMode ends. */
    public void stop() {
        running = false;
        if (getStep() != null) getStep().end();
    }

    /** The step on the screen, or null: all done, the result is up. */
    public PitStep getStep() { return at >= 0 && at < steps.size() ? steps.get(at) : null; }
    public int getNumber() { return at + 1; }
    public List<PitStep> getSteps() { return steps; }
    public boolean isRunning() { return running; }
    public boolean isDone() { return at >= steps.size(); }

    /** It waits for a person's yes or no. */
    public boolean isAsking() {
        PitStep step = getStep();
        return step != null && step.eyes != null && step.mark == Mark.OPEN && !running && (!step.moves || measuredOnce);
    }

    /** What to do now. */
    public String getPrompt() {
        PitStep step = getStep();
        if (step == null) return firstNotPassed() < 0 ? "" : "Y = back to the first one that didn't pass";
        if (running) return "keep holding ...";
        if (isAsking()) return step.eyes + "   A = yes, B = no";
        if (step.mark == Mark.FAIL) return step.moves ? "hold RIGHT TRIGGER = again, A = go on" : "Y = again, A = go on";
        if (step.mark != Mark.OPEN) return "A = go on";
        return tooEarly ? "let go too early: hold it until it stops by itself" : step.task;
    }

    public int count(Mark mark) {
        int n = 0;
        for (PitStep step : steps) if (step.mark == mark) n++;
        return n;
    }

    private int firstNotPassed() {
        for (int i = 0; i < steps.size(); i++) if (steps.get(i).mark == Mark.FAIL) return i;
        for (int i = 0; i < steps.size(); i++) if (steps.get(i).mark == Mark.OPEN) return i;
        return -1;
    }

    /** The whole check in one line. READY: every step passed, or had nothing to check. */
    public String getResult() {
        int failed = count(Mark.FAIL), skipped = count(Mark.SKIPPED), open = count(Mark.OPEN);
        boolean leftOut = false;
        for (PitStep step : steps) leftOut |= step.leftOut;
        String rest = (skipped > 0 ? ", " + skipped + " skipped" : "") + (open > 0 ? ", " + open + " not done" : "");
        return failed > 0 ? failed + " FAILED" + rest : open > 0 || leftOut ? "NOT DONE: " + count(Mark.PASS) + " passed" + rest
                : "READY: " + count(Mark.PASS) + " passed" + rest;
    }

    /** One line per step, for the file. */
    public String toCsv() {
        StringBuilder s = new StringBuilder("item,result,measured\n");
        for (PitStep step : steps) s.append(cell(step.name)).append(',').append(step.mark.name()).append(',').append(cell(step.measured)).append('\n');
        return s.toString();
    }

    private static String cell(String text) { return text.replace(',', ';').replace('\n', ' '); }
}
