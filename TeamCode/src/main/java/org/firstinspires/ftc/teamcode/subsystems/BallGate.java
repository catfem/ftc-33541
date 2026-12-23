package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Servo "ballin": a brake that stops pollen from overflowing into the shooter while intaking.
 *
 * It goes to BALLIN_BRAKE (0, closed) when the robot is initialised and stays there while the
 * shooter is off (loading with the right trigger can't push pollen through). It opens to BALLIN_OPEN
 * whenever the shooter is on, so a burst never waits for the servo. Robot.update() calls update() every loop.
 *
 * Closed it holds with power (BALLIN_HOLD): without, the balls push it open (tried on the robot, 23 Dec 2026). Open it gets
 * BALLIN_RELEASE_S to arrive, then its power is cut (team, 23 Dec): nothing pushes it shut.
 * With BALLIN_HOLD = false it is not held closed either; then each time the intake starts it is sent to closed once more,
 * in case a pollen stood in its way.
 *
 * Optional: if "ballin" is missing from the configuration, the rest of the robot still works.
 */
public class BallGate {

    private final Servo servo;
    private boolean open = false, loading = false, released = false;
    private double sentT;

    public BallGate(HardwareMap hw) { this(hw.tryGet(Servo.class, BALLIN), System.nanoTime() / 1e9); }

    BallGate(Servo servo, double now) {
        this.servo = servo;
        send(now);                                      // closed at INIT
    }

    /** Every loop, also while waiting for START. open: the shooter is on; loading: the intake pulls balls in. */
    public void update(boolean open, boolean loading) { update(open, loading, System.nanoTime() / 1e9); }

    void update(boolean open, boolean loading, double now) {
        boolean again = loading && !this.loading && !open && released;
        this.loading = loading;
        if (open != this.open || again) {               // only on a change: no hub write every loop
            this.open = open;
            send(now);
        } else if (!released && (open || !BALLIN_HOLD) && now - sentT >= BALLIN_RELEASE_S) {
            released = true;
            Flowers.release(servo);
        }
    }

    public void brake() { update(false, false); }

    private void send(double now) {
        released = false;
        sentT = now;
        Flowers.move(servo, open ? BALLIN_OPEN : BALLIN_BRAKE);
    }

    public boolean isAvailable() { return servo != null; }
    public boolean isOpen() { return open; }

    /** Driver Station line. */
    public String getStatus() {
        if (servo == null) return "MISSING - \"" + BALLIN + "\" not in the configuration";
        return String.format(Locale.US, open ? "OPEN (%.2f)%s" : "BRAKE (%.2f)%s", open ? BALLIN_OPEN : BALLIN_BRAKE, released ? ", no power" : "");
    }
}
