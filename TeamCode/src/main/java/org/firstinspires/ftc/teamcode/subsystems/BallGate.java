package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Servo "ballin": a brake that stops pollen from overflowing into the shooter while intaking.
 *
 * It goes to BALLIN_BRAKE (0, closed) when the robot is initialised and stays there while the
 * shooter is off (loading with the right trigger can't push pollen through). It opens to BALLIN_OPEN (0.23)
 * whenever the shooter is on, so a burst never waits for the servo. Robot.update() sets it every loop.
 *
 * Optional: if "ballin" is missing from the configuration, the rest of the robot still works.
 */
public class BallGate {

    private final Servo servo;
    private boolean open = false;

    public BallGate(HardwareMap hw) {
        servo = hw.tryGet(Servo.class, BALLIN);
        if (servo != null) servo.setPosition(BALLIN_BRAKE);   // brake at init
    }

    /** true = open (shooter on), false = brake. */
    public void setOpen(boolean open) {
        if (open == this.open) return;                  // only on a change: no hub write every loop
        this.open = open;
        if (servo != null) servo.setPosition(open ? BALLIN_OPEN : BALLIN_BRAKE);
    }

    public void brake() { setOpen(false); }

    public boolean isOpen() { return open; }

    public boolean isAvailable() { return servo != null; }

    /** Driver Station line. */
    public String getStatus() {
        if (servo == null) return "MISSING - \"" + BALLIN + "\" not in the configuration";
        return open ? String.format(java.util.Locale.US, "OPEN (%.2f)", BALLIN_OPEN)
                    : String.format(java.util.Locale.US, "BRAKE (%.2f)", BALLIN_BRAKE);
    }
}
