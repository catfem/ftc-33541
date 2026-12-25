package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.control.FlywheelModel;

import java.io.IOException;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * The shooter adjusts itself while it shoots (team, 23 Dec 2026: "auto adjust parameters when its loss too much or
 * didn't reach the speed it want"). Only from what the robot can measure, the flywheel's speed:
 *
 *   takes     how much speed one pollen takes (rpm). A new grip layer takes a lot more: with a fixed number one pollen
 *             was counted as two, and the next one was fed into a slow flywheel. Learned at every pollen seen alone.
 *   strength  how hard the motor really pushes, as a share of the calibrated model (rubbing, a warm motor, an old
 *             calibration). Learned while the flywheel climbs or holds without pollen, so before the first shot too.
 *   extra     per pollen 2-4: it left more than ADJUST_SHORT_RPM below its aim again and again although the numbers
 *             above are right: its supply waits until the flywheel would be this much (rpm) further. Less than 0: it leaves above its
 *             aim, so its supply starts that much earlier (from ADJUST_EARLY_RPM on; as many then leave above the aim as below it).
 *
 * It can't see where a pollen lands: the scoring window and the aims are still learned only from gamepad 2 reports (an aim
 * only drops when the flywheel can't reach it). The supply still runs at full power; only when it lets a pollen go changes.
 * Takes and extra only from full bursts (team, 23 Dec 2026): when fewer than 4 pollen were counted, both go back to what they
 * were before that burst (BurstController). Every number has limits (ADJUST_*). AUTO_ADJUST = false: all fixed, as before.
 *
 * CONSISTENT (team, 25 Dec 2026: "make it consistent learning"):
 *   - Saved after every full burst (FILE_NAME) and read again after the robot was switched off. Until then every power-on started from the
 *     normal numbers. How strong the motor is counts only for the flywheel model it was measured with.
 *   - "extra" doesn't run after every single burst any more: in 139 real bursts one burst's error told nothing about the next (correlation
 *     -0.07 to 0.05), yet the waits went from -16 to -80 rpm and back. Once a pollen has left ADJUST_KNOWN times its steps are ADJUST_CALM as
 *     big; it settles at the same place. Much too slow twice in a row, or ADJUST_SAME_SIDE times on the same side of its aim, is hardly
 *     chance: then the full step again.
 */
public class AutoAdjust {

    private static final int N = 4;

    private static final String FILE_NAME = "33541_shooter_adjust.txt";

    private static AutoAdjust kept = null;
    /** The one all OpModes share. The first one since the robot was switched on reads what was saved; the flywheel model is loaded before. */
    public static AutoAdjust shared() {
        if (kept == null) {
            kept = new AutoAdjust();
            kept.load();
        }
        kept.prevT = -1;                                     // a new OpMode has its own clock
        kept.freeSince = -1;
        return kept;
    }
    /** Everything back to normal (tests, simulator). */
    public static void forget() { kept = new AutoAdjust(); }
    /** Tests: the robot's power switch. */
    static void switchedOff() { kept = null; }

    private double takes = POLLEN_TAKES_RPM, strength = 1;
    private final double[] extra = {0, -ADJUST_EARLY_RPM, -ADJUST_EARLY_RPM, -ADJUST_EARLY_RPM};
    /** Pollen 2-4: how often they have left, how many times in a row much too slow, and on the same side of the aim (+ above, - below). */
    private final int[] seen = new int[N], slow = new int[N], side = new int[N];
    private double lostSum = 0, pushSum = 0, prevT = -1, prevRpm = 0, freeSince = -1;

    /** What one pollen takes from the flywheel now (rpm). */
    public double getTakes() { return AUTO_ADJUST ? takes : POLLEN_TAKES_RPM; }
    /** The motor's push as a share of the saved model (1 = as calibrated). */
    public double getStrength() { return AUTO_ADJUST ? strength : 1; }
    /** Pollen k (0-3) needs the flywheel this much further when the supply lets it go (rpm). */
    public double getExtra(int k) { return AUTO_ADJUST ? extra[k] : 0; }

    /** The flywheel as it really is: the saved model with the learned push. */
    public FlywheelModel real(FlywheelModel saved) {
        return !AUTO_ADJUST || strength == 1 ? saved : saved.withStrength(strength);
    }

    /**
     * Every loop. free = no pollen near the flywheel. power / volts = what the reading shows now (SHOT_SENSOR_LAG ago).
     * Adds up what the motor should have added to the speed and what is missing from it, and corrects the strength with
     * every ADJUST_PUSH_RPM of push. It works the same climbing and holding.
     */
    public void wheel(double now, boolean free, double rpm, double power, double volts, FlywheelModel real) {
        double dt = now - prevT, was = prevRpm;
        boolean ok = prevT >= 0 && dt > 0 && dt < 0.1;
        prevT = now;
        prevRpm = rpm;
        // Below ADJUST_FROM_RPM the battery reading is behind; coasting down says nothing about the push.
        if (!free || !ok || was < ADJUST_FROM_RPM || power < 0.35 || real.steadyRpm(power, volts) < was - 300) {
            freeSince = -1;
            return;
        }
        if (freeSince < 0) freeSince = now;
        if (now - freeSince < 0.08) return;                  // the reading is a 50 ms average
        double push = real.push(power, volts) * dt;
        pushSum += push;
        lostSum += push - real.drag(was) * dt - (rpm - was);
        if (pushSum < ADJUST_PUSH_RPM) return;
        strength = Range.clip(strength * (1 - ADJUST_STRENGTH_SHARE * lostSum / pushSum), ADJUST_STRENGTH_MIN, ADJUST_STRENGTH_MAX);
        pushSum = lostSum = 0;
    }

    /** One hit is over and it was one pollen: it took this much speed. */
    public void pollenTook(double rpm) {
        // Nearly twice as much may be two pollen that were seen as one: not a measurement.
        if (Double.isNaN(rpm) || rpm < 100 || rpm > ADJUST_TWO_POLLEN * takes) return;
        takes = Range.clip(takes + ADJUST_TAKES_SHARE * (rpm - takes), ADJUST_TAKES_MIN, ADJUST_TAKES_MAX);
    }

    /** Pollen k (0-3), let go by the supply when its speed was right, left at exit instead of aim. */
    public void left(int k, double aim, double exit) {
        if (k < 1 || k >= N || Double.isNaN(aim + exit)) return;
        // Up quickly, down slowly: it settles where about one pollen in four is still that short. Below 0 as many above the aim as below it.
        boolean tooSlow = exit < aim - ADJUST_SHORT_RPM;
        double by = tooSlow ? ADJUST_UP_RPM : extra[k] > 0 ? -ADJUST_DOWN_RPM : ADJUST_DOWN_RPM * Math.signum(aim - exit);
        slow[k] = tooSlow ? slow[k] + 1 : 0;
        side[k] = exit >= aim ? Math.max(0, side[k]) + 1 : Math.min(0, side[k]) - 1;
        if (++seen[k] > ADJUST_KNOWN && slow[k] < 2 && Math.abs(side[k]) < ADJUST_SAME_SIDE) by *= ADJUST_CALM;
        extra[k] = Range.clip(extra[k] + by, -ADJUST_EARLY_MAX, ADJUST_EXTRA_MAX);
    }

    /** What the pollen taught so far, to go back to (the motor's strength is measured between the bursts). */
    double[] state() {
        double[] s = new double[1 + 4 * N];
        s[0] = takes;
        for (int k = 0; k < N; k++) {
            s[1 + k] = extra[k];
            s[1 + N + k] = seen[k];
            s[1 + 2 * N + k] = slow[k];
            s[1 + 3 * N + k] = side[k];
        }
        return s;
    }
    void back(double[] state) {
        takes = state[0];
        for (int k = 0; k < N; k++) {
            extra[k] = state[1 + k];
            seen[k] = (int) state[1 + N + k];
            slow[k] = (int) state[1 + 2 * N + k];
            side[k] = (int) state[1 + 3 * N + k];
        }
    }

    // ------------------------------------------------------------------ the file

    private static String model() { return MODEL_A + "," + MODEL_B + "," + MODEL_C; }

    /** The file's text: all it knows now. */
    String text() {
        StringBuilder s = new StringBuilder("# what the shooter measured by itself (AutoAdjust): a pollen takes, the motor's push with this flywheel model, pollen 2-4: wait, seen\n");
        s.append("takes=").append(takes).append("\npush=").append(strength).append("\nmodel=").append(model()).append('\n');
        for (int k = 1; k < N; k++) s.append("pollen").append(k + 1).append('=').append(extra[k]).append(',').append(seen[k]).append('\n');
        return s.toString();
    }

    /** Beside the drive loop (BurstController). Not saved: the next power-on starts from what was saved before. */
    static void save(String text) {
        try {
            SafeFile.write(SafeFile.settings(FILE_NAME), text);
        } catch (IOException | RuntimeException ignored) {
            // it is used until the robot is switched off
        }
    }

    private void load() {
        if (!ShooterGainStore.persist) return;
        double push = Double.NaN;
        String model = "";
        try {
            for (String line : SafeFile.read(SafeFile.settings(FILE_NAME)).split("\n")) {
                String[] kv = line.trim().split("=");
                if (kv.length != 2) continue;
                if (kv[0].equals("model")) model = kv[1];
                else if (kv[0].equals("takes")) takes = limit(kv[1], ADJUST_TAKES_MIN, ADJUST_TAKES_MAX, takes);
                else if (kv[0].equals("push")) push = limit(kv[1], ADJUST_STRENGTH_MIN, ADJUST_STRENGTH_MAX, 1);
                else for (int k = 1; k < N; k++) if (kv[0].equals("pollen" + (k + 1))) {
                    String[] v = kv[1].split(",");
                    extra[k] = limit(v[0], -ADJUST_EARLY_MAX, ADJUST_EXTRA_MAX, extra[k]);
                    seen[k] = v.length < 2 ? 0 : (int) limit(v[1], 0, 1e6, 0);
                }
            }
        } catch (IOException | RuntimeException ignored) {
            // nothing to read: the normal numbers
        }
        // Another flywheel model, or a flywheel that was WEAK: most likely calibrated or repaired since. It is measured again while spinning up.
        if (push >= ADJUST_WEAK && model.equals(model())) strength = push;
    }

    /** This number inside its limits; not a number: what it was. */
    private static double limit(String text, double min, double max, double was) {
        try {
            double v = Double.parseDouble(text.trim());
            return Double.isNaN(v) ? was : Range.clip(v, min, max);
        } catch (NumberFormatException e) {
            return was;
        }
    }

    /** The model was just calibrated: the motor pushes as it says again. */
    public void calibrated() { strength = 1; }

    /** One line for the Driver Station. */
    public String describe() {
        if (!AUTO_ADJUST) return "AUTO ADJUST off";
        return String.format(Locale.US, "AUTO ADJUST: a pollen takes %.0f rpm (normal %.0f) | flywheel push %.0f%%%s | pollen 2-4 wait for %+.0f %+.0f %+.0f rpm",
                takes, POLLEN_TAKES_RPM, 100 * strength, isWeak() ? " !! WEAK: rubbing, hot motor?" : "", extra[1], extra[2], extra[3]);
    }

    /** The flywheel is clearly weaker than calibrated: something for the team to look at. */
    public boolean isWeak() { return getStrength() < ADJUST_WEAK; }
}
