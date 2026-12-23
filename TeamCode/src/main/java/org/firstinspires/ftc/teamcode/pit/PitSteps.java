package org.firstinspires.ftc.teamcode.pit;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import org.firstinspires.ftc.teamcode.subsystems.BallCounter;

import java.util.List;
import java.util.Locale;
import java.util.function.Consumer;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** The steps of the Pit Check, and what is good enough for each (PIT_* in RobotConstants). */
public final class PitSteps {

    private PitSteps() { }

    private static String say(String format, Object... values) { return String.format(Locale.US, format, values); }

    /** A step whose part is missing in the configuration, or that this robot doesn't have. */
    public static PitStep missing(String name, String config, boolean optional) {
        return new PitStep(name, "", null, false) {
            @Override protected void begin(double t) { }
            @Override protected boolean run(double t) {
                String why = "\"" + config + "\" is not in the robot configuration";
                return optional ? skip(why + " (not needed)") : fail(why);
            }
        };
    }

    public static PitStep battery(DoubleSupplier volts) {
        return new PitStep("Battery", "measuring", null, false) {
            private double start, sum;
            private int n;

            @Override protected void begin(double t) { start = t; sum = n = 0; }

            @Override protected boolean run(double t) {
                sum += volts.getAsDouble();
                n++;
                if (t - start < 0.5) return false;
                String v = say("%.2f V", sum / n);
                return sum / n >= AUTO_BATTERY_V ? pass(v) : fail(v + say(": a match needs %.1f V, change it", AUTO_BATTERY_V));
            }
        };
    }

    /** Are all names in the robot configuration that is active now? */
    public static PitStep names(List<String> missing, int all) {
        return new PitStep("Configuration", "", null, false) {
            @Override protected void begin(double t) { }
            @Override protected boolean run(double t) {
                return missing.isEmpty() ? pass("all " + all + " names found")
                        : fail("missing: " + String.join(" ", missing) + (missing.size() > all / 2 ? ". Is the right configuration active?" : ""));
            }
        };
    }

    /**
     * A motor: PIT_RUN_S forward, a short stop, PIT_RUN_S back.
     * @param amps its current
     * @param rpm  its speed, + = forward, or null: it has no encoder, only a person can see it
     */
    public static final class Turn extends PitStep {
        private final double power, minRpm;
        private final DoubleConsumer motor;
        private final DoubleSupplier amps, rpm;
        private double start, ampsForward, ampsBack, rpmForward, rpmBack;
        private boolean measured = false;

        public Turn(String name, String task, String eyes, double power, DoubleConsumer motor, DoubleSupplier amps, DoubleSupplier rpm, double minRpm) {
            super(name, task, eyes, true);
            this.power = power;
            this.motor = motor;
            this.amps = amps;
            this.rpm = rpm;
            this.minRpm = minRpm;
        }

        @Override protected void begin(double t) {
            start = t;
            ampsForward = ampsBack = rpmForward = rpmBack = 0;
            measured = false;
        }

        @Override protected boolean run(double t) {
            double s = t - start, second = PIT_RUN_S + PIT_PAUSE_S;
            boolean forward = s < PIT_RUN_S, back = s >= second && s < second + PIT_RUN_S;
            motor.accept(forward ? power : back ? -power : 0);
            // the second half of each way: the start takes more current
            if (forward && s > PIT_RUN_S / 2) {
                ampsForward = follow(ampsForward, amps.getAsDouble());
                if (rpm != null) rpmForward = follow(rpmForward, rpm.getAsDouble());
            } else if (back && s > second + PIT_RUN_S / 2) {
                ampsBack = follow(ampsBack, amps.getAsDouble());
                if (rpm != null) rpmBack = follow(rpmBack, rpm.getAsDouble());
            }
            show(values());
            if (s < second + PIT_RUN_S) return false;
            measured = true;
            if (rpm == null || rpmForward >= minRpm && rpmBack <= -minRpm) return pass(values());
            if (rpmForward <= -minRpm && rpmBack >= minRpm) return fail(values() + " | it counts backward");
            return fail(values() + " | " + (getAmps() < PIT_NO_AMPS ? NO_CURRENT : "it takes current but doesn't turn: jammed, or its encoder cable is out"));
        }

        /** The first value as it is, then smoothly: one bad reading doesn't decide. */
        private static double follow(double now, double value) { return now == 0 ? value : now + 0.3 * (value - now); }

        private String values() {
            return (rpm == null ? "" : say("%.0f / %.0f rpm, ", rpmForward, rpmBack)) + say("%.1f / %.1f A", ampsForward, ampsBack);
        }

        @Override protected void end() { motor.accept(0); }

        @Override protected String hint() {
            return !measured ? "" : getAmps() < PIT_NO_AMPS ? NO_CURRENT : "it gets current: turn it by hand, is it stuck, slipping or wired the wrong way?";
        }

        /** Mean of both ways, NaN = not measured. */
        public double getAmps() { return measured ? (Math.abs(ampsForward) + Math.abs(ampsBack)) / 2 : Double.NaN; }

        private static final String NO_CURRENT = "no current: look at its motor cable and its port";
    }

    /** What stands out between the wheels, "" = nothing or not all measured. Only a hint: no limit for it is known. */
    public static String compare(List<Turn> wheels) {
        for (Turn w : wheels) if (Double.isNaN(w.getAmps())) return "";
        String said = "";
        for (Turn w : wheels) {
            double others = 0;
            for (Turn o : wheels) if (o != w) others += o.getAmps() / (wheels.size() - 1);
            double times = w.getAmps() / Math.max(0.05, others);
            if (Math.abs(w.getAmps() - others) < 0.15 || times < 1.6 && times > 0.6) continue;
            said += (said.isEmpty() ? "" : "; ") + w.name + say(" takes %.1f x the current of the others", times);
        }
        return said.isEmpty() ? "" : said + ". Turn all 4 by hand: does one feel different?";
    }

    /** The flywheel with the robot's own speed control. */
    public interface Flywheel {
        /** Every loop: at this speed, or 0 = off. */
        void spin(double rpm);
        double getRpm();
        double getPower();
    }

    /** Up to PIT_SHOOTER_RPM and half a second at that speed. Also keeps how far the battery drops meanwhile, for the step after it. */
    public static final class SpinUp extends PitStep {
        private final Flywheel wheel;
        private final DoubleSupplier volts;
        private double start, rest, lowest = Double.NaN, reachedS, steadyT;

        public SpinUp(Flywheel wheel, DoubleSupplier volts) {
            super("Shooter", say("nothing and nobody near the shooter, no balls in it. Hold RIGHT TRIGGER: it spins up to %.0f rpm", PIT_SHOOTER_RPM), null, true);
            this.wheel = wheel;
            this.volts = volts;
        }

        @Override protected void begin(double t) {
            start = t;
            rest = lowest = volts.getAsDouble();
            reachedS = steadyT = Double.NaN;
        }

        @Override protected boolean run(double t) {
            wheel.spin(PIT_SHOOTER_RPM);
            double s = t - start, rpm = wheel.getRpm(), off = Math.abs(rpm - PIT_SHOOTER_RPM);
            lowest = Math.min(lowest, volts.getAsDouble());
            show(say("%.0f rpm", rpm));
            if (s > 1 && rpm < 200)                                      // its control would go on to full power: off at once
                return fail(say("%.0f rpm at power %.2f: motor cable, encoder cable, or the wheel is stuck", rpm, wheel.getPower()));
            if (Double.isNaN(reachedS) && rpm >= PIT_SHOOTER_RPM - PIT_SHOOTER_OFF_RPM) reachedS = s;
            if (off > PIT_SHOOTER_OFF_RPM) steadyT = Double.NaN;
            else if (Double.isNaN(steadyT)) steadyT = t;
            if (t - steadyT >= 0.5) {
                String is = say("%.0f rpm after %.2f s, holds it with power %.2f", PIT_SHOOTER_RPM, reachedS, wheel.getPower());
                return reachedS <= PIT_SHOOTER_S ? pass(is) : fail(is + say(" (slow: normal is 0.4 s, at most %.1f)", PIT_SHOOTER_S));
            }
            return s >= 4 && fail(Double.isNaN(reachedS) ? say("only %.0f rpm after 4 s", rpm) : say("the speed doesn't settle: %.0f rpm", rpm));
        }

        @Override protected void end() { wheel.spin(0); }

        double getRest() { return rest; }
        /** NaN = it never started. */
        double getDrop() { return rest - lowest; }
    }

    /** How far the battery dropped while the flywheel started: a tired battery or a loose plug drops further. */
    public static PitStep batteryLoad(SpinUp shooter) {
        return new PitStep("Battery under load", "", null, false) {
            @Override protected void begin(double t) { }
            @Override protected boolean run(double t) {
                double drop = shooter.getDrop();
                if (shooter.getMark() != Mark.PASS || Double.isNaN(drop)) return skip("only after the shooter has passed");
                String is = say("%.1f V, %.1f V less while the shooter starts", shooter.getRest(), drop);
                return drop <= PIT_BATTERY_DROP_V ? pass(is) : fail(is + say(" (normal is up to 1.3): another battery, and look at its plug"));
            }
        };
    }

    /** A servo that goes there while the button is held, and back. */
    public static PitStep servo(String name, String task, String eyes, Consumer<Boolean> go) {
        return new PitStep(name, task, eyes, true) {
            private double start;

            @Override protected void begin(double t) { start = t; go.accept(true); }
            @Override protected boolean run(double t) { return t - start >= PIT_SERVO_S && pass(""); }
            @Override protected void end() { go.accept(false); }
            @Override protected String hint() { return "look at its cable, its port and its horn"; }
        };
    }

    /** The light, a second for each color. */
    public static PitStep light(Consumer<String> color) {
        return new PitStep("Light", "", "Does it go red, green, blue?", false) {
            private double start;

            @Override protected void begin(double t) { start = t; }
            @Override protected boolean run(double t) {
                color.accept(new String[]{"red", "green", "blue"}[(int) Math.max(0, t - start) % 3]);
                return false;
            }
            @Override protected String hint() { return "look at its cable and its port"; }
        };
    }

    /** The color sensor at the intake. */
    public interface Eye {
        /** How many readings it has given so far. */
        int getReadings();
        /** Reflection, red, green, blue. */
        int[] getReading();
    }

    public static PitStep colorSensor(Eye eye) {
        return new PitStep("Color sensor", "hold one pollen in front of the sensor at the intake", null, false) {
            private double start, since;
            private int before;

            @Override protected void begin(double t) { start = t; since = Double.NaN; before = eye.getReadings(); }

            @Override protected boolean run(double t) {
                if (eye.getReadings() == before) return t - start > 2 && fail("it doesn't answer: look at its cable");
                int[] v = eye.getReading();
                double in = BallCounter.inches(v[0]);
                BallCounter.Ball ball = in < COLOR_BALL_IN ? BallCounter.kindOf(v[1], v[2], v[3]) : BallCounter.Ball.NONE;
                show(in >= COLOR_BALL_IN ? "sees nothing in front" : say("%.1f in, %s", in, ball == BallCounter.Ball.NONE ? "no ball's color" : ball));
                if (ball != BallCounter.Ball.POLLEN) since = Double.NaN;
                else if (Double.isNaN(since)) since = t;
                return t - since >= 0.3 && pass(say("pollen at %.1f in", in));
            }

            @Override protected String hint() { return "clean it, and look if something is in front of it"; }
        };
    }

    /** The Pinpoint with its two pods. */
    public interface Odometry {
        /** Position to 0 and the gyro calibrates: the robot must stand still. */
        void reset();
        /** Reads it once. @return it answered */
        boolean read();
        /** "READY", or what is wrong. */
        String getStatus();
        /** Inches and radians since the reset. */
        double getX();
        double getY();
        double getHeading();
    }

    /** @param setUp the Odometry Setup is saved    @param checked ... and it knows which way the pods count */
    public static PitStep gyro(Odometry odo, boolean setUp, boolean checked) {
        return new PitStep("Pinpoint", "don't touch the robot", null, false) {
            private double start, readyT, low, high;

            @Override protected void begin(double t) { start = t; readyT = Double.NaN; odo.reset(); }

            @Override protected boolean run(double t) {
                boolean ready = odo.read() && odo.getStatus().equals("READY");
                if (!ready && Double.isNaN(readyT)) return t - start > 3 && fail(odo.getStatus() + ": look at its cable and the pods' cables");
                if (!ready) return false;                                 // one bad reading
                double h = Math.toDegrees(odo.getHeading());
                if (Double.isNaN(readyT)) { readyT = t; low = high = h; }
                low = Math.min(low, h);
                high = Math.max(high, h);
                show(say("heading moved %.2f deg", high - low));
                if (t - readyT < PIT_GYRO_S) return false;
                String is = say("heading moved %.2f deg in %.0f s", high - low, PIT_GYRO_S);
                if (high - low > PIT_GYRO_DEG) return fail(is + say(" (at most %.1f): was the robot touched?", PIT_GYRO_DEG));
                return !setUp ? fail(is + " | no Odometry Setup saved: run it") : pass(is + (checked ? "" : " | run the Odometry Setup again: it doesn't know which way the pods count"));
            }
        };
    }

    /**
     * One pod: the robot is pushed there and back, or its wheel rolled with a finger.
     * @param way "forward" or "left", what comes first
     */
    public static PitStep pod(String name, String way, String wayBack, boolean sideways, Odometry odo) {
        return new PitStep(name, "robot on the floor (or roll the pod with a finger): push it " + say("%.0f", PIT_POD_IN + 2) + " in " + way + ", then back", null, false) {
            private double x, y, there, back, first, fresh;
            private boolean known;
            private double silentT;

            @Override protected void begin(double t) { there = back = first = fresh = 0; known = false; silentT = t; }

            @Override protected boolean run(double t) {
                if (!odo.read()) return t - silentT > 2 && fail("the Pinpoint doesn't answer: look at its cable");
                silentT = t;
                double dx = known ? odo.getX() - x : 0, dy = known ? odo.getY() - y : 0, h = odo.getHeading();
                x = odo.getX();
                y = odo.getY();
                known = true;
                fresh += sideways ? dy * Math.cos(h) - dx * Math.sin(h) : dx * Math.cos(h) + dy * Math.sin(h);
                if (Math.abs(fresh) >= 0.1) {                             // a pod that stands still flickers by a count or two
                    if (fresh > 0) there += fresh;
                    else back -= fresh;
                    fresh = 0;
                }
                show(say("counted %.1f in %s, %.1f in %s", there, way, back, wayBack));
                if (first == 0 && there + back >= 2) first = there - back;
                if (first < 0) return fail(getMeasured() + " | it counts the wrong way: run the Odometry Setup");
                return there >= PIT_POD_IN && back >= PIT_POD_IN && pass(getMeasured());
            }

            @Override protected String hint() {
                return there + back < 1 ? "it counts nothing: the pod's cable, or its wheel doesn't touch the floor"
                        : back < PIT_POD_IN ? "it doesn't count " + wayBack + ": look at the pod's cable and wheel" : "";
            }
        };
    }

    /** @param status {chip temperature (C), pictures per second, tags seen} from the camera itself, null = no answer (yet) */
    public static PitStep camera(Supplier<double[]> status) {
        return new PitStep("Limelight", "waiting for the camera", null, false) {
            private double start;

            @Override protected void begin(double t) { start = t; }

            @Override protected boolean run(double t) {
                double[] s = status.get();
                if (s == null) return t - start > PIT_CAMERA_S && fail("it doesn't answer: its USB cable goes in the blue port, and it needs 20 s after power on");
                show(say("chip %.0f C, %.0f pictures/s, %.0f tag%s", s[0], s[1], s[2], s[2] == 1 ? "" : "s"));
                if (s[0] > PIT_CAMERA_C) return fail(getMeasured() + say(": too hot (over %.0f C), unplug it and let it cool", PIT_CAMERA_C));
                if (s[1] >= PIT_CAMERA_FPS && t - start > 1) return pass(getMeasured());
                return t - start > PIT_CAMERA_S && fail(getMeasured() + ": too few pictures");
            }
        };
    }
}
