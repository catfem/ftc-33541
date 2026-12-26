package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * The goBILDA RGB Indicator Light: a servo named "rgb" (SHOT_LIGHT_NAME). Missing = no light, nothing else changes.
 * One color per state (Sign), the most important one first (team, 23 Dec 2026: "different meaning, purple means 4/4 balls").
 * After INIT, waiting for START: all the colors in turn. It can only change color, not brightness.
 */
public class StatusLight {

    /** What the light says, the most important first. Two colors = it changes between them. */
    public enum Sign {
        SPIT_OUT("red", "off", "spit a ball out: the opponent's nectar (G408)"),
        STUCK("orange", null, "the supply is stuck (or its encoder cable is out)"),
        COUNTED("white", null, "a ball went in"),
        LOW_BATTERY("red", "orange", "put in a full battery: it is nearly empty (all the time: too weak for a burst, at the wall too)"),
        FULL_SHOOT("purple", "green", "4 of 4 balls, and a burst scores from here"),
        FULL_MATH_ONLY("purple", "yellow", "4 of 4 balls; the math says a burst scores from here, the camera doesn't confirm it"),
        FULL("purple", null, "4 of 4 balls"),
        SPEEDING_UP("blue", null, "wait: the flywheel is not at its speed yet"),
        SHOOT("green", null, "a burst scores from here: the math and the camera agree"),
        MATH_ONLY("yellow", null, "the math says a burst scores from here, the camera doesn't confirm it"),
        NO_SHOT("red", null, "no burst scores from here"),
        UNKNOWN("yellow", "off", "it doesn't know if it can score from here: no position, or no spot for this speed"),
        OFF("off", null, "off (SHOT_LIGHT_ON = false)");

        public final String color, second, means;

        Sign(String color, String second, String means) {
            this.color = color;
            this.second = second;
            this.means = means;
        }

        /** For the Driver Station: "PURPLE / GREEN: 4 of 4 balls, ...". */
        public String describe() { return color.toUpperCase(java.util.Locale.US) + (second == null ? "" : " / " + second.toUpperCase(java.util.Locale.US)) + ": " + means; }
    }

    private final Servo light;
    private double lastPos = -1;
    private Sign sign = Sign.UNKNOWN;
    private int ballsBefore = 0;
    private double countedT = -9;
    private boolean batteryLow = false;

    public StatusLight(HardwareMap hw) {
        Servo s = null;
        try {
            s = hw.tryGet(Servo.class, SHOT_LIGHT_NAME);
        } catch (RuntimeException ignored) { }
        light = s;
        set(LIGHT_YELLOW);
    }

    /**
     * Every loop.
     * @param shot    SHOOT, MATH_ONLY, NO_SHOT, LOW_BATTERY, UNKNOWN or OFF: what the place and the battery say (ShotLight.getSign)
     * @param wrong   the opponent's nectar is in the robot
     * @param atSpeed the flywheel is ready, or a burst runs
     */
    public void update(Sign shot, int balls, boolean wrong, boolean shooterOn, boolean atSpeed, boolean stuck) {
        double now = System.nanoTime() * 1e-9;
        if (balls > ballsBefore) countedT = now;
        ballsBefore = balls;
        sign = withBattery(choose(shot, balls, wrong, shooterOn, atSpeed, stuck, now - countedT < LIGHT_COUNTED_S), batteryLow && !shooterOn, now);
        set(position(sign, now));
    }

    /** The battery is nearly empty (BatteryWatch): the light says so now and then, from INIT on. */
    public void setBatteryLow(boolean low) { batteryLow = low; }

    /** A nearly empty battery shows for LIGHT_BATTERY_S every LIGHT_BATTERY_EVERY_S; in between the driver sees the usual sign. */
    static Sign withBattery(Sign sign, boolean low, double t) {
        if (!low || !batteryTurn(t) || sign == Sign.OFF || sign == Sign.SPIT_OUT || sign == Sign.STUCK || sign == Sign.COUNTED) return sign;
        return Sign.LOW_BATTERY;
    }

    private static boolean batteryTurn(double t) { return t % LIGHT_BATTERY_EVERY_S < LIGHT_BATTERY_S; }

    static Sign choose(Sign shot, int balls, boolean wrong, boolean shooterOn, boolean atSpeed, boolean stuck, boolean counted) {
        if (shot == Sign.OFF) return Sign.OFF;
        if (wrong) return Sign.SPIT_OUT;
        boolean loaded = balls == MAX_BALLS && !shooterOn;
        if (stuck && !loaded) return Sign.STUCK;         // full: the supply pushes against the closed gate, of course it stands
        if (counted) return Sign.COUNTED;
        if (shot == Sign.LOW_BATTERY) return shot;       // before "4 of 4" too: driving somewhere else doesn't help
        if (loaded) return shot == Sign.SHOOT ? Sign.FULL_SHOOT : shot == Sign.MATH_ONLY ? Sign.FULL_MATH_ONLY : Sign.FULL;
        return shooterOn && !atSpeed && shot != Sign.NO_SHOT ? Sign.SPEEDING_UP : shot;
    }

    /** The servo position now: the second color every other LIGHT_BLINK_S. */
    public static double position(Sign sign, double t) {
        return position(sign.second != null && (long) Math.floor(t / LIGHT_BLINK_S) % 2 != 0 ? sign.second : sign.color);
    }

    private static double position(String color) {
        switch (color) {
            case "red": return LIGHT_RED;
            case "orange": return LIGHT_ORANGE;
            case "yellow": return LIGHT_YELLOW;
            case "green": return LIGHT_GREEN;
            case "blue": return LIGHT_BLUE;
            case "purple": return LIGHT_VIOLET;
            case "white": return LIGHT_WHITE;
            default: return LIGHT_OFF;
        }
    }

    /**
     * Waits for START like waitForStart(), the light breathing through all its colors: red to violet and back in
     * LIGHT_BREATH_S. Yellow at START. With a nearly empty battery it flashes red and orange in between.
     */
    public void breatheUntilStart(LinearOpMode opMode) { breatheUntilStart(opMode, () -> { }); }

    /** @param eachTime also done about 50 times a second while it waits, and once if START was pressed while the robot still got ready */
    public void breatheUntilStart(LinearOpMode opMode, Runnable eachTime) {
        long start = System.nanoTime();
        do {
            double now = System.nanoTime() * 1e-9;
            if (batteryLow && batteryTurn(now)) set(position(Sign.LOW_BATTERY, now));
            else if (SHOT_LIGHT_ON && LIGHT_BREATH_S > 0) set(breath(now - start * 1e-9));
            eachTime.run();
            if (opMode.opModeInInit()) opMode.sleep(20);
        } while (opMode.opModeInInit());
        set(LIGHT_YELLOW);
    }

    static double breath(double t) {
        return LIGHT_RED + (LIGHT_VIOLET - LIGHT_RED) * (1 - Math.cos(2 * Math.PI * t / LIGHT_BREATH_S)) / 2;
    }

    private void set(double pos) {
        if (!SHOT_LIGHT_ON) pos = LIGHT_OFF;
        if (light == null || pos == lastPos) return;
        light.setPosition(pos);
        lastPos = pos;
    }

    public boolean isAvailable() { return light != null; }
    public Sign getSign() { return sign; }

    /** Driver Station line. */
    public String describe() { return (light == null ? "(no \"" + SHOT_LIGHT_NAME + "\" light) " : "") + sign.describe(); }
}
