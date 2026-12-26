package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.Test;

import java.lang.reflect.Proxy;

import static org.junit.Assert.*;

/** The supply on a simulated 1620 rpm motor whose speed is read like the hub's: 50 ms average, 20 ticks/s steps. */
public class SupplyTest {
    private static final double STALL_NM = 0.53, FREE_RPM = 1620, DT = 0.015;

    private double power, rpm, load, speedUp = 0.1, volts = 12;
    private boolean encoder = true;
    private final double[] recent = new double[50];
    private int n = 0, reads = 0;

    private final Supply supply = new Supply((DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
            new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                if (method.getName().equals("setPower")) power = (Double) args[0];
                if (method.getName().equals("getVelocity")) {
                    reads++;
                    double sum = 0;
                    for (double v : recent) sum += v;
                    return encoder ? Math.round(sum / 50 * RobotConstants.SUPPLY_TICKS_PER_REV / 60 / 20) * 20.0 : 0.0;
                }
                return null;
            }));

    /** One robot loop; the power it sets starts acting now. */
    private void motor() {
        for (int i = 0; i < 15; i++) {
            double torque = STALL_NM * (power * volts / 12 - rpm / FREE_RPM);
            double drag = rpm > 0 || torque > load ? load : torque;
            rpm = Math.max(0, rpm + (torque - drag) / STALL_NM * FREE_RPM / speedUp * 0.001);
            recent[n++ % 50] = rpm;
        }
    }

    private void intake(double seconds) {
        for (double t = 0; t < seconds; t += DT) {
            supply.intake(volts, DT);
            motor();
        }
    }

    @Test public void aJamIsNoticed() {
        volts = 12;
        load = 0.04;
        long ns = System.nanoTime();
        for (int i = 0; i < 100; i++) {                          // 1.5 s of loading
            intake(DT);
            assertFalse("runs, " + i, supply.isStuck(ns += 15_000_000));
        }
        load = 9;                                                // 2 pollen wedged in it
        double after = 0;
        while (!supply.isStuck(ns += 15_000_000)) {
            intake(DT);
            assertTrue("noticed", (after += DT) < 1.5);
        }
        assertTrue(after + " s", after > RobotConstants.SUPPLY_STUCK_S);
        supply.stop();
        assertFalse(supply.isStuck(ns + 15_000_000));
    }

    @Test public void intakingHoldsTheSlowerSpeedOnEveryBattery() {
        for (double v : new double[]{10.5, 12, 13.4}) for (double tau : new double[]{0.05, 0.1, 0.3}) {
            volts = v;
            speedUp = tau;
            load = 0.04;
            supply.stop();
            rpm = 0;
            java.util.Arrays.fill(recent, 0);
            intake(1.5);
            double low = 9999, high = 0;
            for (int i = 0; i < 40; i++) {
                intake(DT);
                low = Math.min(low, rpm);
                high = Math.max(high, rpm);
            }
            String at = v + " V, " + tau + " s: " + low + "-" + high;
            assertTrue(at, low > RobotConstants.SUPPLY_INTAKE_RPM - 60 && high < RobotConstants.SUPPLY_INTAKE_RPM + 60);
        }
    }

    @Test public void theHubIsReadOnlyEverySoOftenAndItHoldsItsSpeedJustAsWell() {
        load = 0.04;
        long ns = 1_000_000_000L;
        double low = 9999, high = 0;
        supply.intakeAt(volts, ns);
        assertTrue("runs from the first loop on", power > 0.3);
        for (int i = 0; i < 200; i++) {                    // 3 s of 15 ms loops
            supply.intakeAt(volts, ns += 15_000_000);
            motor();
            if (i < 100) { reads = 0; continue; }
            low = Math.min(low, rpm);
            high = Math.max(high, rpm);
        }
        assertTrue(low + "-" + high, low > RobotConstants.SUPPLY_INTAKE_RPM - 60 && high < RobotConstants.SUPPLY_INTAKE_RPM + 60);
        assertTrue(reads + " reads in 1.5 s", reads > 30 && reads <= 51);
        supply.stop();
        supply.intakeAt(volts, ns += 15_000_000);
        assertTrue("starts again at once", power > 0.3);
    }

    @Test public void aPollenThatBrakesItGetsMorePowerInsteadOfAStall() {
        load = 0.04;
        intake(1.5);
        double easy = power;
        load = 0.25;                                       // more than half power could ever turn
        intake(0.5);
        assertTrue("power " + easy + " -> " + power, power > easy + 0.3);
        assertTrue("rpm " + rpm, rpm > 600);
        load = 0.04;
        intake(1.5);
        assertEquals(easy, power, 0.1);
        // the same with a fixed power that gives the same speed without the pollen: it only crawls
        load = 0.25;
        for (int i = 0; i < 40; i++) {
            supply.setPower(easy);
            motor();
        }
        assertTrue("fixed power: " + rpm, rpm < 200);
    }

    @Test public void shootingIsPlainFullPowerWhateverTheSpeed() {
        for (double load : new double[]{0, 0.3, 1}) {
            this.load = load;
            intake(0.6);                                   // straight from loading into a burst
            for (int i = 0; i < 40; i++) {
                supply.feed();
                assertEquals(1.0, power, 0);
                assertEquals(RobotConstants.SUPPLY_FEED_POWER, power, 0);
                motor();
            }
            supply.stop();
            assertEquals(0, power, 0);
            supply.reverse();
            assertEquals(-0.6, power, 0);
        }
    }

    @Test public void withoutItsEncoderOrSwitchedOffItIntakesAtFullPowerAsBefore() {
        encoder = false;
        intake(1);
        assertEquals(1, power, 0);
        assertTrue(supply.getStatus(), supply.getStatus().contains("encoder"));
        encoder = true;
        double was = RobotConstants.SUPPLY_INTAKE_RPM;
        try {
            RobotConstants.SUPPLY_INTAKE_RPM = 0;
            intake(DT);
            assertEquals(1, power, 0);
        } finally {
            RobotConstants.SUPPLY_INTAKE_RPM = was;
        }
    }
}
