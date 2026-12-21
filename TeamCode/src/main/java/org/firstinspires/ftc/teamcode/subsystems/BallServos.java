package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Blocker and mirrored flower servos. Hold the last position during a motor stop. */
public final class BallServos {
    private static final double BLOCKER_TRAVEL = 0.5;
    private static final double FLOWER_TRAVEL = 0.7;

    private final Servo blocker;
    private final Servo flower1;
    private final Servo flower2;
    private boolean initialized;
    private boolean blockerMoved;
    private boolean flowersMoved;

    public BallServos(HardwareMap hardwareMap) {
        blocker = hardwareMap.get(Servo.class, "ballin");
        flower1 = hardwareMap.get(Servo.class, "flower1");
        flower2 = hardwareMap.get(Servo.class, "flower2");
        blocker.setDirection(Servo.Direction.REVERSE);
        flower1.setDirection(Servo.Direction.FORWARD);
        flower2.setDirection(Servo.Direction.REVERSE);
    }

    /** First call after START sends the initial positions, then only write on a change. */
    public void update(boolean toggleBlocker, boolean toggleFlowers) {
        if (toggleBlocker) blockerMoved = !blockerMoved;
        if (toggleFlowers) flowersMoved = !flowersMoved;
        if (!initialized || toggleBlocker) {
            blocker.setPosition(blockerMoved ? BLOCKER_TRAVEL : 0);
        }
        if (!initialized || toggleFlowers) {
            double position = flowersMoved ? FLOWER_TRAVEL : 0;
            flower1.setPosition(position);
            flower2.setPosition(position);
        }
        initialized = true;
    }

    public void report(Telemetry telemetry) {
        if (!initialized) {
            telemetry.addLine("Servos waiting for enable");
            return;
        }
        telemetry.addData("Ball blocker", "%.2f", blockerMoved ? BLOCKER_TRAVEL : 0);
        telemetry.addData("Flowers", flowersMoved ? "moved" : "start");
    }
}
