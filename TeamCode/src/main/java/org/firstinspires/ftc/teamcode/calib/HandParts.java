package org.firstinspires.ftc.teamcode.calib;

import org.firstinspires.ftc.teamcode.subsystems.BallCounter;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/** What the robot can't measure alone: one number from a tape measure, a ball held in front of a sensor, a servo looked at. */
public final class HandParts {

    private HandParts() { }

    /** A number that a person reads off something and dials in with the dpad. */
    static class Dial extends Part {
        private final String unit;
        private final double big, small, min, max;
        double value;

        Dial(String name, String task, String unit, double value, double big, double small, double min, double max) {
            super(name, task + ". dpad up / down = " + big + ", right / left = " + small + ". A = that's it");
            this.unit = unit;
            this.value = value;
            this.big = big;
            this.small = small;
            this.min = min;
            this.max = max;
        }

        @Override protected void dial(int up, int right) {
            value = Math.max(min, Math.min(max, value + up * big + right * small));
            tell();
        }

        void tell() { show(say("%.3f %s", value, unit).replaceAll("0+ ", " ").replace(". ", " ")); }
        @Override protected boolean run(double t) { tell(); return false; }
        @Override protected void rest(double t) { tell(); }
        @Override protected boolean accept() { return done(say("%.3f %s", value, unit)); }
    }

    /** Drives CAL_TAPE_IN out from the wall by its pod; a person measures how far it really is. */
    static final class Tape extends Dial {
        private final DriveCalibration drive;
        private boolean there = false;

        private final BooleanSupplier gyroOk;

        /** gyroOk: the gyro counts the way the motors turn, so it may keep the heading. */
        Tape(DriveCalibration.Floor floor, BooleanSupplier gyroOk) {
            super("Pod scale", "hold RIGHT TRIGGER: it drives away from the wall. Then measure from the wall to its back with a tape", "in", CAL_TAPE_IN, 1, 0.125,
                    0.9 * CAL_TAPE_IN, 1.1 * CAL_TAPE_IN);
            drive = DriveCalibration.forTape(floor);
            this.gyroOk = gyroOk;
        }

        @Override void tell() { if (there) super.tell(); }

        @Override protected void rest(double t) {
            drive.rest(t);
            tell();
        }

        @Override protected boolean run(double t) {
            if (there) {
                drive.rest(t);
                tell();
                return false;
            }
            if (!gyroOk.getAsBoolean()) return fail("only after the odometry part has worked");
            if (!drive.run(t)) {
                show(drive.getSays());
                return false;
            }
            drive.rest(t);
            if (drive.getState() == State.FAILED) return fail(drive.getSays());
            there = true;
            value = Math.rint(drive.outCounts / ODO_TICKS_PER_MM / 25.4 * 8) / 8;
            tell();
            return false;
        }

        @Override protected boolean accept() { return there && done(say("%.3f in by the tape, %.2f in by the pod", value, drive.outCounts / ODO_TICKS_PER_MM / 25.4)); }

        /** Counts per mm. */
        double ticks() { return drive.outCounts / value / 25.4; }
    }

    /** A servo's position, moved in small steps while a person looks. It moves only while the trigger is held. */
    static final class Jog extends Dial {
        private final DoubleConsumer servo;
        private final Item item;

        Jog(Item item, String task, DoubleConsumer servo) {
            super(item.label, "hold RIGHT TRIGGER: it moves there. " + task, "", item.get(), 0.05, 0.01, item.min, item.max);
            this.item = item;
            this.servo = servo;
        }

        @Override protected boolean run(double t) {
            servo.accept(value);
            tell();
            return false;
        }

        @Override void tell() { show(say("%.2f   (now %.2f, from %.2f to %.2f)", value, item.get(), item.min, item.max)); }
        @Override protected boolean accept() {
            value = Math.rint(value * 100) / 100;
            return done(say("%.2f", value));
        }
    }

    /** The color sensor: {reflection, ...}, and how many readings there were. */
    public interface Eye {
        int getReadings();
        int[] getReading();
    }

    /** First nothing, then a pollen in front of it: is the limit in between? */
    static final class Ball extends Part {
        private static final int NEEDED = 40;
        private final Eye eye;
        private int seen = -1, count = 0;
        private double sum = 0, empty = Double.NaN;
        /** The limit (in) in the middle of the two; NaN: the one it has is good. */
        double limit = Double.NaN;

        Ball(Eye eye) {
            super("Color sensor", "nothing in front of the sensor: A. Then hold a pollen there, where it goes in: A");
            this.eye = eye;
        }

        @Override protected boolean run(double t) { rest(t); return false; }

        @Override protected void rest(double t) {
            int n = eye.getReadings();
            if (n == seen) return;
            seen = n;
            double near = eye.getReading()[0];
            count = Math.min(count + 1, NEEDED);
            sum += (near - sum) / count;                 // the average of about the last 40
            show(say("%s: %.1f in", Double.isNaN(empty) ? "nothing there" : "pollen there", BallCounter.inches((int) Math.round(sum))));
        }

        @Override protected boolean accept() {
            if (count < NEEDED) return false;
            double near = sum;
            sum = count = 0;
            if (Double.isNaN(empty)) {
                empty = near;
                return false;
            }
            double from = BallCounter.inches((int) Math.round(empty)), to = BallCounter.inches((int) Math.round(near));
            if (to > 4.5 || near < 1.3 * empty) return fail(say("a pollen looks like nothing there (%.1f and %.1f in): clean the sensor, look at its place", to, from));
            // reflection: the limit must be well above nothing (x 1.25) and well below a pollen (x 0.8)
            double now = BallCounter.reflection(COLOR_BALL_IN);
            if (now > 1.25 * empty && now < 0.8 * near) return done(say("a pollen at %.1f in, nothing at %.1f in: the limit of %.1f in is good", to, from, COLOR_BALL_IN));
            limit = BallCounter.inches((int) Math.round(Math.sqrt(empty * near)));
            return done(say("a pollen at %.1f in, nothing at %.1f in", to, from));
        }
    }
}
