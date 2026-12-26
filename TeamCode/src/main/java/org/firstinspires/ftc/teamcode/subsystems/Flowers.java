package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Servos "flower1" and "flower2" (team, 22 Dec 2026): a mirrored pair, flower2 counts its position the other way round,
 * so the two move in opposite directions.
 *
 *  - UP (FLOWER_UP, 0): they drive there, get FLOWER_RELEASE_S to arrive, and are then released: no holding power, so they
 *    can be moved by hand (or by their own weight). FLOWER_HOLD_UP = true: they hold there too.
 *  - DOWN (FLOWER_1_DOWN / FLOWER_2_DOWN): they hold.
 *
 * Nothing moves at INIT. At START both go up: Robot.update() calls update() every loop. Gamepad 2 left trigger + X switches up / down.
 *
 * Optional: a servo that is missing from the configuration is left out, the rest of the robot still works.
 */
public class Flowers {

    private final Servo one, two;
    private boolean started = false, down = false, released = false;
    private double sentT = 0;

    public Flowers(HardwareMap hw) {
        this(hw.tryGet(Servo.class, FLOWER_1), hw.tryGet(Servo.class, FLOWER_2));
    }

    Flowers(Servo one, Servo two) {
        this.one = one;
        this.two = two;
        if (one != null) one.setDirection(Servo.Direction.FORWARD);
        if (two != null) two.setDirection(Servo.Direction.REVERSE);       // the other way round
    }

    /** Every loop after START. */
    public void update() { update(System.nanoTime() / 1e9); }

    void update(double now) {
        if (!started) {
            started = true;
            send(now);
        } else if (!down && !released && !FLOWER_HOLD_UP && now - sentT >= FLOWER_RELEASE_S) {
            released = true;
            release(one);
            release(two);
        }
    }

    /** For Auto: down or up, only sent when it changes. */
    public void setDown(boolean wanted) { if (wanted != down) toggle(); }

    /** Up <-> down. */
    public void toggle() { toggle(System.nanoTime() / 1e9); }

    void toggle(double now) {
        down = !down;
        started = true;
        send(now);
    }

    private void send(double now) {
        released = false;
        sentT = now;
        move(one, down ? FLOWER_1_DOWN : FLOWER_UP);
        move(two, down ? FLOWER_2_DOWN : FLOWER_UP);
    }

    /** The position first, then the power: a released servo doesn't jump to the old one. */
    static void move(Servo servo, double position) {
        if (servo == null) return;
        servo.setPosition(position);
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmEnable();
    }

    static void release(Servo servo) {
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();
    }

    public boolean isDown() { return down; }

    /** Driver Station line. */
    public String getStatus() {
        String missing = (one == null ? " " + FLOWER_1 : "") + (two == null ? " " + FLOWER_2 : "");
        return String.format(Locale.US, "%s %.2f / %.2f%s (GP2 LT + X)%s", down ? "DOWN" : "UP", down ? FLOWER_1_DOWN : FLOWER_UP,
                down ? FLOWER_2_DOWN : FLOWER_UP, released ? ", released" : "",
                missing.isEmpty() ? "" : " | MISSING in the configuration:" + missing);
    }
}
