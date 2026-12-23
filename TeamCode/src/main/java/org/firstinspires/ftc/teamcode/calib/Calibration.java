package org.firstinspires.ftc.teamcode.calib;

import org.firstinspires.ftc.teamcode.calib.Part.State;
import org.firstinspires.ftc.teamcode.tuning.OdometryStore;

import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Goes through everything Auto Calibrate measures (opmodes/AutoCalibrate33541), then shows before and now.
 *
 *  - While the trigger is held it goes on by itself, also from one part to the next. Let go: everything stops at once.
 *  - A part that fails is only a line in the result; the rest goes on.
 *  - A part that needs a person waits for them, and can be left out.
 *  - Nothing is used or saved before save(). What can't be right is never offered.
 */
public final class Calibration {

    /** What the parts use. Any of them may be null: not in the configuration. */
    public static final class Parts {
        public DriveCalibration.Floor floor;
        public FlywheelCalibration.Flywheel flywheel;
        public HandParts.Eye eye;
        public java.util.function.DoubleConsumer gate, flower1, flower2;
        public java.io.File logs;
    }

    private final List<Part> parts = new ArrayList<>();
    private final DriveCalibration drive;
    private final FlywheelCalibration flywheel;
    private final SupplyTiming supply;
    private HandParts.Tape tape;
    private HandParts.Dial width;
    private HandParts.Ball ball;
    private final List<HandParts.Jog> jogs = new ArrayList<>();
    private final List<Item> jogItems = new ArrayList<>();
    private final String missing;

    private int at = 0, cursor = 0;
    private boolean held = false, armed = true;
    private List<Finding> findings = null;
    private boolean asks = false, odometrySure = false;
    private String message = "";

    public Calibration(Parts p) {
        List<String> miss = new ArrayList<>();
        drive = p.floor == null ? null : new DriveCalibration(p.floor);
        if (drive == null) miss.add("odometry (Pinpoint or a drive motor)");
        flywheel = p.flywheel == null ? null : new FlywheelCalibration(p.flywheel, p.logs);
        if (flywheel == null) miss.add("shooter");
        supply = p.logs == null ? null : new SupplyTiming(p.logs);
        if (drive != null) parts.add(drive);
        if (flywheel != null) parts.add(flywheel);
        if (supply != null) parts.add(supply);
        if (drive != null) {
            parts.add(tape = new HandParts.Tape(p.floor, () -> drive.getState() == State.DONE || drive.getState() == State.SKIPPED && OdometryStore.checked));
            parts.add(width = new HandParts.Dial("Robot width", "measure the robot from side to side with a tape, the widest place", "in", ROBOT_LEFT_IN + ROBOT_RIGHT_IN, 1, 0.125, 12, 18));
        }
        if (p.eye != null) parts.add(ball = new HandParts.Ball(p.eye));
        else miss.add("color sensor");
        if (p.gate == null) miss.add("gate");
        else {
            jog(Item.GATE_CLOSED, "it must hold the balls back", p.gate);
            jog(Item.GATE_OPEN, "the balls must pass, the arm must not press on the plate", p.gate);
        }
        if (p.flower1 == null || p.flower2 == null) miss.add("flower arms");
        else {
            jog(Item.FLOWER_1, "room in front! It must be down without pressing", p.flower1);
            jog(Item.FLOWER_2, "room in front! It must be down without pressing", p.flower2);
        }
        missing = String.join(", ", miss);
    }

    private void jog(Item item, String task, java.util.function.DoubleConsumer servo) {
        HandParts.Jog j = new HandParts.Jog(item, task, servo);
        jogs.add(j);
        jogItems.add(item);
        parts.add(j);
    }

    // ------------------------------------------------------------------ loop

    /** Every loop. hold = the trigger; the others only when they were just pressed. */
    public void update(double t, boolean hold, boolean ok, boolean skip, int up, int right) {
        Part part = getPart();
        if (part == null) return;
        if (!hold) armed = true;
        held = hold && armed;
        if (up != 0 || right != 0) part.dial(up, right);
        boolean over;
        if (skip && !held) {
            part.rest(t);
            part.state = State.SKIPPED;
            over = true;
        } else if (ok && !part.isAlone() && part.accept()) {
            over = true;
        } else if (held) {
            over = part.run(t);
        } else {
            part.rest(t);
            over = false;
        }
        if (!over) return;
        part.rest(t);
        at++;
        Part next = getPart();
        // straight on to the next one, also held; but what a person must get ready for only after letting go
        if (next == null) findings = find();
        else if (!next.isAlone()) armed = false;
        held = held && armed;
    }

    /** Everything off, e.g. the OpMode ends. */
    public void stop(double t) { if (getPart() != null) getPart().rest(t); }

    /** The part on now, or null: the result is up. */
    public Part getPart() { return at < parts.size() ? parts.get(at) : null; }
    public List<Part> getParts() { return Collections.unmodifiableList(parts); }
    public int getNumber() { return at + 1; }
    public boolean isRunning() { return held && getPart() != null; }
    public String getMissing() { return missing; }

    // ------------------------------------------------------------------ the result

    /** null = not measured yet. */
    public List<Finding> getFindings() { return findings; }
    public int getCursor() { return cursor; }
    public String getMessage() { return message; }
    /** A person must say if the first turn was to the left. */
    public boolean isAsking() { return asks; }

    public void moveCursor(int down) { if (findings != null) cursor = Math.max(0, Math.min(findings.size() - 1, cursor + down)); }

    /** Leaves this line out, or takes it again. */
    public void toggle() {
        if (findings == null || findings.isEmpty()) return;
        Finding f = findings.get(cursor);
        if (!f.values.isEmpty()) f.take = !f.take;
    }

    /** "Was the first turn to the left?" Motors and gyro mirrored would look right to the robot. */
    public void answer(boolean left) {
        if (!asks) return;
        asks = false;
        odometrySure = left;
        if (left) return;
        for (Finding f : findings) if (hasOdometry(f) || f.values.containsKey(Item.FRONT)) {
            f.values.clear();
            f.take = false;
            f.note = "not used: it turned right first. The Pinpoint is upside down AND left and right drive motors are swapped (LF <-> RF, LB <-> RB): fix both, measure again";
        }
    }

    private static boolean hasOdometry(Finding f) {
        for (Item i : f.values.keySet()) if (i.home == Item.Home.ODOMETRY) return true;
        return false;
    }

    public boolean canSave() {
        if (findings == null || asks) return false;
        for (Finding f : findings) if (f.take) return true;
        return false;
    }

    public void save() {
        if (!canSave()) return;
        Map<Item, Double> chosen = new EnumMap<>(Item.class);
        for (Finding f : findings) if (f.take) chosen.putAll(f.values);
        message = CalibrationStore.save(chosen, odometrySure);
        for (Finding f : findings) if (f.take && message.startsWith("SAVED")) {
            f.take = false;
            f.note = "saved";
        }
    }

    public void undo() {
        message = CalibrationStore.undo();
        if (findings != null) for (Finding f : findings) if (f.note.equals("saved")) f.note = "put back";
    }

    private List<Finding> find() {
        List<Finding> out = new ArrayList<>();
        double ticks = tape != null && tape.getState() == State.DONE ? tape.ticks() : Double.NaN;
        boolean scale = Item.TICKS.isBelievable(ticks) && Math.abs(ticks / ODO_TICKS_PER_MM - 1) > 0.004;       // 1/8 in of tape = 0.3 %
        double was = ODO_TICKS_PER_MM, perMm = scale ? ticks : was;
        if (drive != null && drive.getState() == State.DONE) {
            asks = true;
            double leftMm = -drive.forwardSign * drive.forwardPerRad / perMm, aheadMm = drive.sidewaysSign * drive.sidewaysPerRad / perMm;
            Finding pods = new Finding("Pods").put(Item.FORWARD_SIGN, drive.forwardSign).put(Item.SIDEWAYS_SIGN, drive.sidewaysSign)
                    .put(Item.FORWARD_LEFT, leftMm).put(Item.SIDEWAYS_AHEAD, aheadMm);
            out.add(pods.offer(!OdometryStore.checked || drive.forwardSign != ODO_FORWARD_SIGN || drive.sidewaysSign != ODO_SIDEWAYS_SIGN
                    || Math.abs(leftMm - ODO_FORWARD_LEFT_MM) > 2 || Math.abs(aheadMm - ODO_SIDEWAYS_AHEAD_MM) > 2));
            Finding gyro = new Finding("Gyro");
            gyro.note = Part.say("a whole turn reads %.2f deg, standing it drifts %.1f deg a minute%s", 360 * drive.gyroSays, drive.driftDegMin,
                    Math.abs(drive.driftDegMin) > CAL_DRIFT_DEG_MIN ? " (much: warm it up, INIT again)" : "");
            double off = Math.abs(drive.gyroSays - 1);
            if (drive.gyroUnsure > 0.002) gyro.note += "; left and right don't agree: measure again";
            else if (!Double.isNaN(scalarNow) && off > 0.0008 && off > 2 * drive.gyroUnsure) gyro.put(Item.YAW_SCALAR, scalarNow / drive.gyroSays);
            out.add(gyro.offer(true));
            out.add(size());
        } else if (scale && drive != null) {
            // the pods didn't move, only their mm did
            out.add(new Finding("Pods").put(Item.FORWARD_LEFT, ODO_FORWARD_LEFT_MM * was / perMm).put(Item.SIDEWAYS_AHEAD, ODO_SIDEWAYS_AHEAD_MM * was / perMm).offer(true));
        }
        if (tape != null && tape.getState() == State.DONE) out.add(new Finding("Pod scale").put(Item.TICKS, ticks).offer(scale));
        if (flywheel != null && flywheel.getState() == State.DONE) {
            out.add(new Finding("Flywheel").put(Item.MODEL_A, flywheel.model.a).put(Item.MODEL_B, flywheel.model.b).put(Item.MODEL_C, flywheel.model.c).offer(flywheel.isNews()));
            Finding coast = new Finding("Flywheel without power");
            if (Double.isNaN(flywheel.coastTau)) coast.note = "not clear";
            else coast.put(Item.COAST_TAU, flywheel.coastTau).put(Item.COAST_FLOOR, flywheel.coastFloor);
            // what counts: how fast it slows down at 4500 rpm
            double now = (4500 - SHOOTER_COAST_FLOOR_RPM) / SHOOTER_COAST_TAU, is = (4500 - flywheel.coastFloor) / flywheel.coastTau;
            out.add(coast.offer(Math.abs(is / now - 1) > 0.08));
        }
        if (supply != null && supply.travel != null) {
            Finding f = new Finding("Supply timing");
            Item[] items = {Item.TRAVEL_1, Item.TRAVEL_2, Item.TRAVEL_3, Item.TRAVEL_4};
            boolean news = false;
            for (int k = 0; k < 4; k++) {
                boolean off = Math.abs(supply.travel[k] - POLLEN_TRAVEL_S[k]) > CAL_TRAVEL_OFF_S;
                if (off) f.put(items[k], Math.rint(supply.travel[k] * 1000) / 1000);
                news |= off;
            }
            out.add(f.offer(news));
        }
        if (ball != null && ball.getState() == State.DONE) {
            Finding f = new Finding("Color sensor");
            if (!Double.isNaN(ball.limit)) f.put(Item.BALL_IN, ball.limit);
            out.add(f.offer(!Double.isNaN(ball.limit)));
        }
        for (int i = 0; i < jogs.size(); i++) if (jogs.get(i).getState() == State.DONE)
            out.add(new Finding("Servo").put(jogItems.get(i), jogs.get(i).value).offer(Math.abs(jogs.get(i).value - jogItems.get(i).get()) > 0.004));
        for (Part p : parts) if (p.getState() == State.FAILED) {
            Finding f = new Finding(p.name + " NOT MEASURED");
            f.note = p.getSays();
            out.add(f);
        }
        return out;
    }

    private double scalarNow = Double.NaN;

    /** The scale the Pinpoint has now: every one has its own from goBILDA. NaN: it can't be read, so none is offered. */
    public void setScalarNow(double scalar) { scalarNow = scalar; }

    /**
     * The turning point (what the pods follow) is not exactly in the middle, so its distance to the back is not known; but the width is: both
     * sides together. In the code's numbers the back stays ROBOT_BACK_IN (INIT counts on it).
     */
    private Finding size() {
        Finding f = new Finding("Robot size");
        boolean measured = width != null && width.getState() == State.DONE;
        double wide = measured ? width.value : ROBOT_LEFT_IN + ROBOT_RIGHT_IN, back = (wide - drive.left - drive.right) / 2;
        if (Math.abs(drive.closed) > 1) {
            f.note = Part.say("back at the wall it was %.1f in off: not used", Math.abs(drive.closed));
            return f;
        }
        if (Math.abs(back - ROBOT_BACK_IN) > 1.5) {
            f.note = Part.say("the turning point would be %.1f in from the back (%.1f in the code): not used%s", back, ROBOT_BACK_IN, measured ? "" : ". Measure its width");
            return f;
        }
        double front = drive.front + 2 * back - ROBOT_BACK_IN, left = drive.left + back, right = drive.right + back;
        f.put(Item.FRONT, Math.rint(front * 20) / 20).put(Item.LEFT, Math.rint(left * 20) / 20).put(Item.RIGHT, Math.rint(right * 20) / 20);
        // only with a measured width it is surer than before
        if (measured) f.put(Item.SIZE_UNSURE, Math.min(1, Math.max(0.5, 2 * Math.abs(drive.closed))));
        else f.note = Part.say("if it is %.1f in wide", wide);
        return f.offer(measured || Math.abs(front - ROBOT_FRONT_IN) > 0.4 || Math.abs(left - ROBOT_LEFT_IN) > 0.4 || Math.abs(right - ROBOT_RIGHT_IN) > 0.4);
    }

    /** For the file: every part, every number before and now. */
    public String toCsv() {
        StringBuilder s = new StringBuilder("what,state,says\n");
        for (Part p : parts) s.append(cell(p.name)).append(',').append(p.getState().name()).append(',').append(cell(p.getSays())).append('\n');
        if (findings != null) for (Finding f : findings) s.append(cell(f.name)).append(',').append(f.note.equals("saved") ? "SAVED" : f.take ? "OFFERED" : "NOT USED").append(',').append(cell(f.toString())).append('\n');
        return s.toString();
    }

    private static String cell(String text) { return text.replace(',', ';').replace('\n', ' '); }
}
