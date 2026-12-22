package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Servo "ballin": a brake that stops pollen from overflowing into the shooter while intaking.
 *
 * It goes to BALLIN_BRAKE (-0.03, closed) when the robot is initialised and stays there while the
 * shooter is off (loading with the right trigger can't push pollen through). It opens to BALLIN_OPEN (0.2)
 * whenever the shooter is on, so a burst never waits for the servo. Robot.update() sets it every loop.
 *
 * A servo's position normally ends at 0 (a 600 us signal) and the SDK turns anything lower into 0. For a lower BALLIN_BRAKE
 * the signal range starts lower (-0.03 = 546 us), never under 500 us, the usual lower limit of a servo. Every other position
 * stays where it was, and the SDK sets the normal range again before the next OpMode.
 *
 * Optional: if "ballin" is missing from the configuration, the rest of the robot still works.
 */
public class BallGate {

    private static final double LEAST_US = 500;

    private final Servo servo;
    /** The lowest position the signal range reaches now (0 = normal). */
    private double lowest = 0;
    private boolean open = false;

    public BallGate(HardwareMap hw) {
        this(hw.tryGet(Servo.class, BALLIN));
    }

    BallGate(Servo servo) {
        this.servo = servo;
        double want = Math.min(BALLIN_BRAKE, BALLIN_OPEN);
        if (want < 0 && servo instanceof PwmControl) {
            PwmControl.PwmRange r = ((PwmControl) servo).getPwmRange();
            double span = r.usPulseUpper - r.usPulseLower, us = Math.max(LEAST_US, r.usPulseLower + want * span);
            if (us < r.usPulseLower) {
                ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(us, r.usPulseUpper, r.usFrame));
                lowest = (us - r.usPulseLower) / span;
            }
        }
        move(BALLIN_BRAKE);                             // brake at init
    }

    private void move(double position) {
        if (servo != null) servo.setPosition(Range.clip((position - lowest) / (1 - lowest), 0, 1));
    }

    /** true = open (shooter on), false = brake. */
    public void setOpen(boolean open) {
        if (open == this.open) return;                  // only on a change: no hub write every loop
        this.open = open;
        move(open ? BALLIN_OPEN : BALLIN_BRAKE);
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
