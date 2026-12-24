package org.firstinspires.ftc.teamcode.web;

import java.security.SecureRandom;
import java.util.Locale;
import java.util.Map;

import static org.firstinspires.ftc.teamcode.RobotConstants.WEB_DRIVE_TIMEOUT_MS;

/**
 * Driving from a computer: the mailbox between the page's Drive tab (the web server's threads, FieldViewWeb "/drive") and the
 * OpMode "33541: Computer Drive" (its loop). HOME / PRACTICE ONLY: at an event only the Driver Station may drive a robot (manual TU14,
 * R704, R901, R904). So this is the only OpMode that opens it: while any other one runs, the match TeleOp and Auto too, the page can't move
 * anything.
 *
 * What stops the robot:
 *  - no fresh command for WEB_DRIVE_TIMEOUT_MS (Wi-Fi, the browser closed or in the background, the computer asleep). Every command carries
 *    the robot's own clock from the last answer, so one that hung in the Wi-Fi for a while is known to be old and moves nothing;
 *  - STOP on any page (it needs no PIN), B on gamepad 1, STOP on the Driver Station.
 * After every break all keys have to be let go once before it drives again. The sticks of gamepad 1 always win over the computer.
 * The PIN is new at every START and only on the Driver Station's screen: only somebody at the robot can let a computer drive.
 *
 * Plain Java, times in ms from any clock (now()).
 */
public final class WebDrive {

    public static final String OPMODE = "33541: Computer Drive";

    /** Longer without a command: that computer is gone, it has to give the PIN again. */
    static final long GONE_MS = 3000;
    /** So many wrong PINs, then none is taken for LOCK_MS. */
    static final int WRONG_PINS = 5;
    static final long LOCK_MS = 10_000;
    private static final long PAD_MS = 300;

    /** What the computer wants, -1 to 1. */
    public static final class Sticks {
        public final double forward, right, turn;
        /** The direction (rad, in the frame Localizer.getHeading counts in) that "forward" means. NaN: the robot's front. */
        public final double up;

        Sticks(double forward, double right, double turn, double up) {
            double size = Math.max(1, Math.hypot(forward, right));
            this.forward = forward / size;
            this.right = right / size;
            this.turn = Math.max(-1, Math.min(1, turn));
            this.up = up;
        }

        public boolean isStill() { return forward == 0 && right == 0 && turn == 0; }

        /** {forward, right} as the robot sees it. */
        public double[] toRobot(double heading) {
            if (Double.isNaN(up)) return new double[]{forward, right};
            double c = Math.cos(heading - up), s = Math.sin(heading - up);
            return new double[]{forward * c - right * s, forward * s + right * c};
        }
    }

    private static final SecureRandom random = new SecureRandom();
    private static boolean open = false;
    private static String pin = "", key = null, why = "";
    private static int wrong = 0;
    private static long lockedUntil = 0, heard = 0, number = 0, padAt = 0;
    private static Sticks sticks = null;
    private static boolean letGo = true;

    private WebDrive() { }

    public static long now() { return System.nanoTime() / 1_000_000; }

    // ------------------------------------------------------------------ the OpMode

    /** At START. Returns the PIN to show. */
    public static synchronized String open() {
        open = true;
        pin = String.format(Locale.US, "%04d", random.nextInt(10_000));
        wrong = 0;
        lockedUntil = 0;
        padAt = Long.MIN_VALUE / 2;                                              // long ago
        leave("");
        return pin;
    }

    public static synchronized void close() {
        open = false;
        leave("");
    }

    /** Every loop: what to drive, or null = nobody drives, no power on the wheels. */
    public static synchronized Sticks read(long now) {
        if (!open || key == null) return null;
        check(now);
        return key == null || letGo || now - padAt < PAD_MS ? null : sticks;
    }

    /** Gamepad 1 drives: the computer has to let go before its turn comes again. */
    public static synchronized void padDrives(long now) {
        padAt = now;
        letGo = true;
    }

    /** Whoever drives from a computer is out until the PIN is given again. */
    public static synchronized void stop(String by) { leave(by); }

    /** For the Driver Station. */
    public static synchronized String describe(long now) {
        if (key == null) return "nobody drives" + (why.isEmpty() ? "" : " (" + why + ")");
        if (now - heard > WEB_DRIVE_TIMEOUT_MS) return "STOPPED: no connection to the computer";
        if (now - padAt < PAD_MS) return "gamepad 1 drives";
        return letGo ? "connected, waits until all keys are let go" : sticks.isStill() ? "connected, stands" : "THE COMPUTER DRIVES";
    }

    // ------------------------------------------------------------------ the page

    /**
     * One question from the page, answered in JSON: {"now": the robot's clock, "open": the OpMode runs, "key": yours (null: you don't drive), "state", "say"}.
     * op: join (with the PIN), drive (with the key), stop (anybody).
     */
    static synchronized String ask(String op, String givenPin, String givenKey, Map<String, String> ask, long now) {
        if (open && key != null) check(now);
        String state = "off", say;
        boolean mine = false;
        if ("stop".equals(op)) {
            leave("STOP on the page");
            say = "Stopped.";
        } else if (!open) {
            say = "Start \"" + OPMODE + "\" on the Driver Station first.";
        } else if ("join".equals(op)) {
            say = join(givenPin, now);
            mine = say.isEmpty();
        } else {
            mine = key != null && key.equals(givenKey);
            say = mine ? "" : key != null ? "Another computer drives now." : why.isEmpty() ? "Give the PIN on the Driver Station's screen." : "Stopped: " + why + ".";
            if (mine) take(ask, now);
        }
        if (mine) {
            state = now - padAt < PAD_MS ? "pad" : letGo ? "wait" : "go";
            say = state.equals("pad") ? "Gamepad 1 drives." : state.equals("wait") ? "Let go of all keys first." : "You drive.";
        }
        return "{\"now\":" + now + ",\"open\":" + open + ",\"key\":" + (mine ? "\"" + key + "\"" : "null") + ",\"state\":\"" + state + "\",\"say\":\""
                + say.replace("\\", "\\\\").replace("\"", "\\\"") + "\"}";
    }

    /** "" = this computer drives now, else why not. */
    private static String join(String given, long now) {
        if (now < lockedUntil) return "Too many wrong PINs. Wait " + ((lockedUntil - now) / 1000 + 1) + " s.";
        if (!pin.equals(given)) {
            if (++wrong % WRONG_PINS == 0) lockedUntil = now + LOCK_MS;
            return "That is not the PIN on the Driver Station.";
        }
        wrong = 0;
        if (key != null) return "Another computer drives. Press STOP there first.";
        leave("");
        key = Long.toHexString(random.nextLong());
        heard = now;
        return "";
    }

    private static void take(Map<String, String> ask, long now) {
        long n = (long) number(ask, "n"), at = (long) number(ask, "at");
        double f = number(ask, "f"), r = number(ask, "r"), t = number(ask, "t"), up = number(ask, "up");
        if (n <= number || at > now || Double.isNaN(f + r + t)) return;          // came after a newer one, or not a command
        number = n;
        if (now - at > WEB_DRIVE_TIMEOUT_MS) {
            letGo = true;                                                        // it hung somewhere: what it says is old
            return;
        }
        heard = Math.max(heard, at);
        sticks = new Sticks(f, r, t, up);
        if (sticks.isStill()) letGo = false;
    }

    /** Too long without a command. */
    private static void check(long now) {
        if (now - heard > WEB_DRIVE_TIMEOUT_MS) letGo = true;
        if (now - heard > GONE_MS) leave("no connection to the computer");
    }

    private static void leave(String because) {
        key = null;
        why = because;
        number = 0;
        letGo = true;
        sticks = new Sticks(0, 0, 0, Double.NaN);
    }

    /** NaN: not there, or not a number. */
    private static double number(Map<String, String> ask, String name) {
        String text = ask.get(name);
        if (text == null) return Double.NaN;
        try {
            double v = Double.parseDouble(text);
            return Double.isInfinite(v) ? Double.NaN : v;
        } catch (NumberFormatException e) {
            return Double.NaN;
        }
    }
}
