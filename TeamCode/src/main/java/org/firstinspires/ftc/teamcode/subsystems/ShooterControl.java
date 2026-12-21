package org.firstinspires.ftc.teamcode.subsystems;

/** Flywheel setpoint and readiness. All speeds here are flywheel RPM. */
final class ShooterControl {
    // The generic FTC motor type spans several gearboxes. Verify this profile with Hardware Check.
    private static final double TICKS_PER_OUTPUT_REV = 28.0;
    private static final double MAX_OUTPUT_RPM = 6000.0;
    private static final double FLYWHEEL_REVS_PER_OUTPUT_REV = 1.0;
    static final double TICKS_PER_REV = TICKS_PER_OUTPUT_REV / FLYWHEEL_REVS_PER_OUTPUT_REV;
    static final double MAX_RPM = MAX_OUTPUT_RPM * FLYWHEEL_REVS_PER_OUTPUT_REV;

    private static final double RPM_STEP = 250.0;
    private static final double TOLERANCE = 0.05;
    private static final long SETTLE_MS = 200;
    private static final long MAX_SAMPLE_GAP_MS = 100;

    private double targetRpm = Math.min(3000.0, MAX_RPM);
    private boolean enabled;
    private boolean ready;
    private boolean tracking;
    private long inRangeSince;
    private long lastSample;

    static double toTicksPerSecond(double rpm) {
        return rpm * TICKS_PER_REV / 60.0;
    }

    static double toRpm(double ticksPerSecond) {
        return ticksPerSecond * 60.0 / TICKS_PER_REV;
    }

    void adjustTarget(int steps) {
        double next = Math.max(0, Math.min(MAX_RPM, targetRpm + steps * RPM_STEP));
        if (next != targetRpm) {
            targetRpm = next;
            resetReadiness();
            if (targetRpm == 0) enabled = false;
        }
    }

    void toggle() {
        enabled = !enabled && targetRpm > 0;
        resetReadiness();
    }

    void stop() {
        enabled = false;
        resetReadiness();
    }

    void sample(double rpm, long nowMs) {
        boolean inRange = enabled && targetRpm > 0
                && Math.abs(rpm - targetRpm) <= targetRpm * TOLERANCE;
        if (!inRange) {
            resetReadiness();
            return;
        }
        if (!tracking || nowMs - lastSample > MAX_SAMPLE_GAP_MS) {
            inRangeSince = nowMs;
            tracking = true;
        }
        lastSample = nowMs;
        ready = nowMs - inRangeSince >= SETTLE_MS;
    }

    private void resetReadiness() {
        tracking = false;
        ready = false;
    }

    boolean isEnabled() { return enabled; }
    boolean isReady() { return ready; }
    double targetRpm() { return targetRpm; }
}
