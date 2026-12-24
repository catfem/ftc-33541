package org.firstinspires.ftc.teamcode.calib;

import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.Locale;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/** A number that was set by hand and "33541: Auto Calibrate" can measure: where it lives, where it is saved, what is believable. */
public enum Item {

    FORWARD_SIGN("forwardSign", "Forward pod counts", "", 0, Home.ODOMETRY, -1, 1, () -> RobotConstants.ODO_FORWARD_SIGN, v -> RobotConstants.ODO_FORWARD_SIGN = v),
    SIDEWAYS_SIGN("sidewaysSign", "Sideways pod counts", "", 0, Home.ODOMETRY, -1, 1, () -> RobotConstants.ODO_SIDEWAYS_SIGN, v -> RobotConstants.ODO_SIDEWAYS_SIGN = v),
    FORWARD_LEFT("forwardLeftMm", "Forward pod, left of the middle", "mm", 1, Home.ODOMETRY, -200, 200, () -> RobotConstants.ODO_FORWARD_LEFT_MM, v -> RobotConstants.ODO_FORWARD_LEFT_MM = v),
    SIDEWAYS_AHEAD("sidewaysAheadMm", "Sideways pod, ahead of the middle", "mm", 1, Home.ODOMETRY, -250, 250, () -> RobotConstants.ODO_SIDEWAYS_AHEAD_MM, v -> RobotConstants.ODO_SIDEWAYS_AHEAD_MM = v),
    TICKS("ticksPerMm", "Pod counts per mm", "", 3, Home.ODOMETRY, 18.3, 21.5, () -> RobotConstants.ODO_TICKS_PER_MM, v -> RobotConstants.ODO_TICKS_PER_MM = v),
    YAW_SCALAR("yawScalar", "Gyro scale", "", 5, Home.ODOMETRY, 0.9, 1.1, () -> RobotConstants.ODO_YAW_SCALAR, v -> RobotConstants.ODO_YAW_SCALAR = v),

    MODEL_A("modelA", "Flywheel: push", "rpm/s", 0, Home.SHOOTER, 1, 1e5, () -> RobotConstants.MODEL_A, v -> RobotConstants.MODEL_A = v),
    MODEL_B("modelB", "Flywheel: drag", "1/s", 0, Home.SHOOTER, 1, 1e5, () -> RobotConstants.MODEL_B, v -> RobotConstants.MODEL_B = v),
    MODEL_C("modelC", "Flywheel: friction", "rpm/s", 0, Home.SHOOTER, -500, 5000, () -> RobotConstants.MODEL_C, v -> RobotConstants.MODEL_C = v),

    COAST_TAU("coastTau", "Flywheel: slows down in", "s", 2, Home.OTHER, 0.6, 5, () -> RobotConstants.SHOOTER_COAST_TAU, v -> RobotConstants.SHOOTER_COAST_TAU = v),
    COAST_FLOOR("coastFloor", "Flywheel: slows down towards", "rpm", 0, Home.OTHER, -1500, 1500, () -> RobotConstants.SHOOTER_COAST_FLOOR_RPM, v -> RobotConstants.SHOOTER_COAST_FLOOR_RPM = v),
    FRONT("robotFrontIn", "Middle to the front", "in", 2, Home.OTHER, 6, 12, () -> RobotConstants.ROBOT_FRONT_IN, v -> RobotConstants.ROBOT_FRONT_IN = v),
    LEFT("robotLeftIn", "Middle to the left side", "in", 2, Home.OTHER, 5.5, 9.5, () -> RobotConstants.ROBOT_LEFT_IN, v -> RobotConstants.ROBOT_LEFT_IN = v),
    RIGHT("robotRightIn", "Middle to the right side", "in", 2, Home.OTHER, 5.5, 9.5, () -> RobotConstants.ROBOT_RIGHT_IN, v -> RobotConstants.ROBOT_RIGHT_IN = v),
    SIZE_UNSURE("robotSizeUnsureIn", "... may be wrong by", "in", 2, Home.OTHER, 0, 2, () -> RobotConstants.ROBOT_SIZE_UNSURE_IN, v -> RobotConstants.ROBOT_SIZE_UNSURE_IN = v),
    TRAVEL_1("pollenTravel1", "Supply up to pollen 1", "s", 3, Home.OTHER, 0.03, 0.15, () -> RobotConstants.POLLEN_TRAVEL_S[0], v -> RobotConstants.POLLEN_TRAVEL_S[0] = v),
    TRAVEL_2("pollenTravel2", "Supply up to pollen 2", "s", 3, Home.OTHER, 0.03, 0.15, () -> RobotConstants.POLLEN_TRAVEL_S[1], v -> RobotConstants.POLLEN_TRAVEL_S[1] = v),
    TRAVEL_3("pollenTravel3", "Supply up to pollen 3", "s", 3, Home.OTHER, 0.03, 0.15, () -> RobotConstants.POLLEN_TRAVEL_S[2], v -> RobotConstants.POLLEN_TRAVEL_S[2] = v),
    TRAVEL_4("pollenTravel4", "Supply up to pollen 4", "s", 3, Home.OTHER, 0.03, 0.15, () -> RobotConstants.POLLEN_TRAVEL_S[3], v -> RobotConstants.POLLEN_TRAVEL_S[3] = v),
    BALL_IN("colorBallIn", "A ball is nearer than", "in", 2, Home.OTHER, 0.5, 5.5, () -> RobotConstants.COLOR_BALL_IN, v -> RobotConstants.COLOR_BALL_IN = v),
    /** The gate never above 0.25: its arm would press on the shooter's side plate. */
    GATE_CLOSED("gateClosed", "Gate closed", "", 2, Home.OTHER, 0, 0.10, () -> RobotConstants.BALLIN_BRAKE, v -> RobotConstants.BALLIN_BRAKE = v),
    GATE_OPEN("gateOpen", "Gate open", "", 2, Home.OTHER, 0.10, 0.25, () -> RobotConstants.BALLIN_OPEN, v -> RobotConstants.BALLIN_OPEN = v),
    /** The arms never further than the team had them (0.68 on 22 Dec 2026, 0.66 on 24 Dec). */
    FLOWER_1("flower1Down", "Flower arm 1 down", "", 2, Home.OTHER, 0.40, 0.68, () -> RobotConstants.FLOWER_1_DOWN, v -> RobotConstants.FLOWER_1_DOWN = v),
    FLOWER_2("flower2Down", "Flower arm 2 down", "", 2, Home.OTHER, 0.40, 0.66, () -> RobotConstants.FLOWER_2_DOWN, v -> RobotConstants.FLOWER_2_DOWN = v);

    /** The file it is saved in: the odometry setup's, the shooter's, or the calibration's own. */
    public enum Home { ODOMETRY, SHOOTER, OTHER }

    public final String key, label, unit;
    public final int digits;
    public final Home home;
    public final double min, max;
    /** What RobotConstants.java says. Right for Home.OTHER: only the calibration changes those, and it asks here first. */
    public final double code;
    private final DoubleSupplier get;
    private final DoubleConsumer set;

    Item(String key, String label, String unit, int digits, Home home, double min, double max, DoubleSupplier get, DoubleConsumer set) {
        this.key = key;
        this.label = label;
        this.unit = unit;
        this.digits = digits;
        this.home = home;
        this.min = min;
        this.max = max;
        this.get = get;
        this.set = set;
        code = get.getAsDouble();
    }

    public double get() { return get.getAsDouble(); }
    public void set(double v) { set.accept(v); }
    public boolean isBelievable(double v) { return v >= min && v <= max; }

    /** "12.3 mm" */
    public String say(double v) {
        if (Double.isNaN(v)) return "its own";
        if (this == FORWARD_SIGN || this == SIDEWAYS_SIGN) return v < 0 ? "backwards" : "the normal way";
        return String.format(Locale.US, "%." + digits + "f%s", v, unit.isEmpty() ? "" : " " + unit);
    }

    static Item of(String key) {
        for (Item i : values()) if (i.key.equals(key)) return i;
        return null;
    }
}
