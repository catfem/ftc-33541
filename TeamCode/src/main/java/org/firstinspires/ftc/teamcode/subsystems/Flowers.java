package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Servos "flower1" and "flower2" (team, 22 Dec 2026): a mirrored pair. They always get the same position, and flower2
 * counts it the other way round, so the two move in opposite directions.
 *
 * Nothing moves at INIT. At START both go to FLOWER_START (0): Robot.update() calls start() every loop, only the first
 * call does something. Gamepad 2 right trigger switches between FLOWER_START and FLOWER_MOVED, like X in
 * "33541: Shooter Bot" (same positions, same directions).
 *
 * Optional: a servo that is missing from the configuration is left out, the rest of the robot still works.
 */
public class Flowers {

    private final Servo one, two;
    private boolean started = false, moved = false;

    public Flowers(HardwareMap hw) {
        this(hw.tryGet(Servo.class, FLOWER_1), hw.tryGet(Servo.class, FLOWER_2));
    }

    Flowers(Servo one, Servo two) {
        this.one = one;
        this.two = two;
        if (one != null) one.setDirection(Servo.Direction.FORWARD);
        if (two != null) two.setDirection(Servo.Direction.REVERSE);       // the other way round
    }

    /** After START: both to 0, once. */
    public void start() {
        if (started) return;
        started = true;
        send();
    }

    /** From 0 to FLOWER_MOVED or back. */
    public void toggle() {
        moved = !moved;
        started = true;
        send();
    }

    private void send() {
        double position = moved ? FLOWER_MOVED : FLOWER_START;
        if (one != null) one.setPosition(position);
        if (two != null) two.setPosition(position);
    }

    public boolean isMoved() { return moved; }

    /** Driver Station line. */
    public String getStatus() {
        String missing = (one == null ? " " + FLOWER_1 : "") + (two == null ? " " + FLOWER_2 : "");
        return String.format(Locale.US, "%.2f (GP2 right trigger)%s", moved ? FLOWER_MOVED : FLOWER_START,
                missing.isEmpty() ? "" : " | MISSING in the configuration:" + missing);
    }
}
