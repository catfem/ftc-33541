package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.junit.After;
import org.junit.Test;

import java.lang.reflect.Proxy;

/** The gate's signal (us) as the SDK would send it: also below the servo's normal end. */
public class BallGateTest {

    private final double brake = BALLIN_BRAKE, opened = BALLIN_OPEN;
    private PwmControl.PwmRange range = PwmControl.PwmRange.defaultRange;
    private double us = Double.NaN;
    private final Servo servo = (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(),
            new Class<?>[]{Servo.class, PwmControl.class}, (p, m, a) -> {
        if (m.getName().equals("getPwmRange")) return range;
        if (m.getName().equals("setPwmRange")) range = (PwmControl.PwmRange) a[0];
        if (m.getName().equals("setPosition")) {
            double x = Math.max(0, Math.min(1, (Double) a[0]));                      // ServoImpl clips
            us = range.usPulseLower + x * (range.usPulseUpper - range.usPulseLower);
        }
        return null;
    });

    @After public void back() {
        BALLIN_BRAKE = brake;
        BALLIN_OPEN = opened;
    }

    private void check(double closed, double open, double closedUs, double openUs) {
        range = PwmControl.PwmRange.defaultRange;
        BALLIN_BRAKE = closed;
        BALLIN_OPEN = open;
        BallGate gate = new BallGate(servo);
        assertEquals("at INIT", closedUs, us, 0.01);
        gate.setOpen(true);
        assertEquals("shooter on", openUs, us, 0.01);
        gate.setOpen(false);
        assertEquals("shooter off", closedUs, us, 0.01);
    }

    @Test public void goesPastTheNormalEnd() { check(-0.03, 0.2, 546, 960); }

    @Test public void normalPositionsAreUnchanged() { check(0.2, 0, 960, 600); }

    @Test public void neverUnderWhatTheServoTakes() { check(-0.5, 0.2, 500, 960); }

    @Test public void aMissingServoIsLeftOut() { new BallGate((Servo) null).setOpen(true); }
}
