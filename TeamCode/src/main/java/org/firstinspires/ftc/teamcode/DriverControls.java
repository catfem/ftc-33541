package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Keep the button edges and motor commands for a loop on the same gamepad snapshot. */
final class DriverControls {
    private static final double DEADZONE = 0.05;
    // These signs match the team's tested stick directions on 33541.
    private static final int STRAFE_SIGN = -1;
    private static final int TURN_SIGN = -1;

    private boolean stopped;
    Gamepad current = new Gamepad();
    Gamepad previous = new Gamepad();

    boolean read(Gamepad source) {
        Gamepad spare = previous;
        previous = current;
        current = spare;
        current.copy(source);
        if (current.a) {
            stopped = true;
        } else if (stopped && current.right_bumper && !previous.right_bumper && neutral()) {
            stopped = false;
            return false; // Keep motors at zero through the re-arm frame.
        }
        return !stopped;
    }

    private static double stick(double axis) {
        return Math.abs(axis) < DEADZONE ? 0 : axis;
    }

    double forward() { return stick(-current.left_stick_y); }
    double strafe() { return stick(STRAFE_SIGN * current.left_stick_x); }
    double turn() { return stick(TURN_SIGN * current.right_stick_x); }
    boolean feed() { return current.right_trigger > DEADZONE; }
    boolean reverse() { return current.left_trigger > DEADZONE; }

    private boolean neutral() {
        return forward() == 0 && strafe() == 0 && turn() == 0 && stick(current.right_stick_y) == 0
                && !feed() && !reverse() && !current.left_bumper
                && !current.b && !current.x && !current.y
                && !current.dpad_up && !current.dpad_down && !current.dpad_left && !current.dpad_right;
    }

    boolean stopped() { return stopped; }

    void report(Telemetry telemetry) {
        if (stopped()) {
            telemetry.addLine("STOPPED - release all controls, then press RB to re-arm");
        } else {
            telemetry.addLine("A = latch motor stop");
        }
    }
}
