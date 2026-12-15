package org.firstinspires.ftc.teamcode.control;

/**
 * Team 33541 shooter + supply controller. Plain Java (no FTC classes), so the exact same code
 * runs on the robot and in the simulator (tools/ShooterSim) that tuned it.
 *
 * - Shooter: PIDF on flywheel RPM, scaled for battery voltage, never driven backwards.
 * - Supply:  PIDF on supply output-shaft RPM. While feeding it holds one constant speed (no
 *            waiting for the shooter), so the balls go out as a steady, evenly spaced stream.
 * - Boost:   feedforward: extra shooter power while feeding, so the flywheel starts each
 *            burst with a little extra speed in hand.
 * - Kick:    each ball takes about 1.4 J (3000 RPM) of the flywheel's ~7 J, faster than the
 *            PID alone puts it back (the hub's speed reading lags about 40 ms). So while
 *            feeding, the shooter goes to kickPower (full power) as soon as it is kickDrop
 *            below target (or at once if kickDrop < 0), and back to the PID once it is above
 *            target * (1 + kickEnd).
 * - Feed:    two speeds, set by supply travel (never by the shooter, so it never waits).
 *            Start: feedRpm (feedRpmHigh at feedHighTarget, interpolated above feedSlowFrom),
 *            slow enough that the motor refills the flywheel between balls; each ball is
 *            pushed into the supply wheel by the ball behind it. Finish: once the supply has
 *            turned feedFinishRevs, it goes to feedFinishRpm (full speed), because the last
 *            ball has nothing behind it and only gets out if the supply wheel drags it up
 *            fast. feedRpm = feedFinishRpm gives plain full-speed feeding.
 */
public class ShooterFeedController {

    /** All tunable numbers in one place (the simulator searches over these). */
    public static class Gains {
        // Shooter PIDF: RPM error -> motor power at 12 V.
        public double shooterKP, shooterKI, shooterKD, shooterKF;
        public double shooterILimit = 0.15, shooterIZone = 250, shooterDFilter = 0.7;
        // Supply PIDF: supply output-shaft RPM error -> motor power at 12 V.
        public double supplyKP, supplyKI, supplyKD, supplyKF;
        public double supplyILimit = 0.2, supplyIZone = 200, supplyDFilter = 0.5;
        /** Lowest supply power the PIDF may command (negative = may brake). */
        public double supplyMinPower = -1.0;
        /** Supply RPM while shooting, start of the burst, at targets up to feedSlowFrom. */
        public double feedRpm;
        /** Start-of-burst supply RPM at a feedHighTarget target (time between balls interpolated). */
        public double feedRpmHigh = 1150;
        /** Shooter targets (RPM) between which the start feed goes from feedRpm to feedRpmHigh. */
        public double feedSlowFrom = 3000, feedHighTarget = 4000;
        /** Supply output revolutions after feeding starts at which the supply goes full speed. */
        public double feedFinishRevs = 3.0;
        /** Supply RPM for the finish (the last ball). */
        public double feedFinishRpm = 1150;
        /** Supply RPM while collecting with the shooter off. */
        public double collectRpm;
        /** Extra shooter power (at 12 V) while feeding. */
        public double boost;
        /** Kick: start it once the shooter is this fraction below target while feeding
         *  (negative = as soon as feeding starts). */
        public double kickDrop = 0.03;
        /** Kick: stop it once the shooter is above target * (1 + kickEnd) (negative = below). */
        public double kickEnd = 0.0;
        /** Kick: shooter power during the kick, at 12 V (1 or more = full power). */
        public double kickPower = 1.0;
        /** Shooter counts as READY within this fraction of the target. */
        public double readyTolerance = 0.05;

        /**
         * The gains the robot uses (ShooterBot33541, ShooterSysId33541), tuned in the
         * simulator (tools/shooter-sim) against the robot fitted from its SysId logs
         * (2026-12-15, two flywheels on the shooter motor: 3 shooter, 2 supply, 5 bursts at
         * 3000-6000 RPM, 25 g balls, ball drag x2.5 at 3000 RPM and x1.75 at 4000 so each
         * ball's speed loss matches the logs), for continuous feeding (no waiting for the
         * shooter): a slow start spaces balls 1-3 so the flywheel refills between them, then
         * full speed throws the last ball. Tuned for the fastest burst that keeps all 4 balls
         * within 3% exit speed (ShooterSim --burst-weight 120 --max-spread 3): in the simulator
         * all 4 are out in 0.53 s at 3000 RPM, 0.76 s at 3500 and 1.0 s at 4000. Paste new tuned values here.
         */
        public static Gains tuned() {
            Gains g = new Gains();
            // Shooter PIDF: RPM error -> power at 12 V.
            g.shooterKP = 0.00135107;
            g.shooterKI = 0.00818694;
            g.shooterKD = 0.00000642087;
            g.shooterKF = 0.000170902;
            // Supply PIDF: supply output-shaft RPM error -> power at 12 V.
            g.supplyKP = 0.00133741;
            g.supplyKI = 0.0168228;
            g.supplyKD = 0.0;
            g.supplyKF = 0.00200000;
            // The supply may brake (negative power) to hold its speed.
            g.supplyMinPower = -1.0;
            // Integral may add up to 0.5 power, enough to push the ball queue at slow speeds.
            g.supplyILimit = 0.5;
            // Feed: slow start so the flywheel refills between balls, full speed for the last ball.
            g.feedRpm = 463;      // start: supply RPM while shooting at up to 3000 RPM
            g.feedRpmHigh = 231;  // start: supply RPM while shooting at 4000 RPM
            g.feedFinishRevs = 3.5; // supply revs after RT is pressed (~ball 3 in): full speed
            g.feedFinishRpm = 1150;
            g.collectRpm = 1000;  // supply RPM while collecting with the shooter off
            g.boost = 0.0;     // extra shooter power while feeding
            // Kick: full power whenever the shooter is more than 2.6% below target while feeding.
            g.kickDrop = 0.0256;
            g.kickEnd = -0.0354;
            g.kickPower = 1.158;
            return g;
        }

        public Gains copy() {
            Gains g = new Gains();
            g.shooterKP = shooterKP; g.shooterKI = shooterKI; g.shooterKD = shooterKD; g.shooterKF = shooterKF;
            g.shooterILimit = shooterILimit; g.shooterIZone = shooterIZone; g.shooterDFilter = shooterDFilter;
            g.supplyKP = supplyKP; g.supplyKI = supplyKI; g.supplyKD = supplyKD; g.supplyKF = supplyKF;
            g.supplyILimit = supplyILimit; g.supplyIZone = supplyIZone; g.supplyDFilter = supplyDFilter;
            g.supplyMinPower = supplyMinPower; g.feedRpm = feedRpm; g.collectRpm = collectRpm;
            g.feedRpmHigh = feedRpmHigh; g.feedSlowFrom = feedSlowFrom; g.feedHighTarget = feedHighTarget;
            g.feedFinishRevs = feedFinishRevs; g.feedFinishRpm = feedFinishRpm;
            g.boost = boost; g.readyTolerance = readyTolerance;
            g.kickDrop = kickDrop; g.kickEnd = kickEnd; g.kickPower = kickPower;
            return g;
        }
    }

    public static final double NOMINAL_VOLTAGE = 12.0;

    public final Gains gains;
    public final PIDFController shooterPid;
    public final PIDFController supplyPid;

    // Outputs of the last update().
    public double shooterPower, supplyPower, intakePower;
    public double supplyTargetRpm;
    public boolean ready;
    /** True while the burst kick drives the shooter. */
    public boolean kicking;
    /** True once the supply has gone to full speed for the last ball. */
    public boolean feedFinishing;

    // Supply position (revs) when feeding started; NaN while not feeding.
    private double feedStartRevs = Double.NaN;

    public ShooterFeedController(Gains g) {
        gains = g;
        // PID output is in "power at 12 V"; it's scaled for the battery and only then clipped to
        // 1, so the cap here must be above 1 or a charged battery (> 12 V) could never reach
        // full power.
        shooterPid = new PIDFController(g.shooterKP, g.shooterKI, g.shooterKD, g.shooterKF,
                0.0, NOMINAL_VOLTAGE / 6.0, g.shooterILimit, g.shooterIZone, g.shooterDFilter);
        supplyPid = new PIDFController(g.supplyKP, g.supplyKI, g.supplyKD, g.supplyKF,
                g.supplyMinPower * NOMINAL_VOLTAGE / 6.0, NOMINAL_VOLTAGE / 6.0,
                g.supplyILimit, g.supplyIZone, g.supplyDFilter);
    }

    /**
     * @param dt          seconds since last call
     * @param shooterOn   shooter switched on
     * @param targetRpm   shooter target RPM
     * @param feedIn      feed button held (run intake + supply forward)
     * @param feedReverse reverse button held (clear a jam; bypasses everything)
     * @param shooterRpm  measured flywheel RPM
     * @param supplyRpm   measured supply output-shaft RPM
     * @param supplyRevs  supply output-shaft position in revolutions (encoder ticks / ticks per rev)
     * @param voltage     battery voltage
     */
    public void update(double dt, boolean shooterOn, double targetRpm, boolean feedIn,
                       boolean feedReverse, double shooterRpm, double supplyRpm, double supplyRevs,
                       double voltage) {
        double comp = NOMINAL_VOLTAGE / Math.max(voltage, 6.0);
        boolean shooting = shooterOn && targetRpm > 0;

        boolean feeding = feedIn && !feedReverse;
        ready = shooting && Math.abs(targetRpm - shooterRpm) <= targetRpm * gains.readyTolerance;

        // ---- Kick ----
        if (shooting && feeding) {
            if (shooterRpm < targetRpm * (1 - gains.kickDrop)) kicking = true;
            if (shooterRpm > targetRpm * (1 + gains.kickEnd)) kicking = false;
        } else {
            kicking = false;
        }

        // ---- Shooter ----
        if (shooting) {
            shooterPid.holdIntegral = kicking; // the kick overrides the PID: don't wind it up
            double p = shooterPid.update(targetRpm, shooterRpm, dt);
            if (feeding) p += gains.boost;
            shooterPower = clip(p * comp, 0.0, 1.0);
            if (kicking) shooterPower = Math.max(shooterPower, clip(gains.kickPower * comp, 0.0, 1.0));
        } else {
            shooterPid.reset();
            shooterPower = 0;
        }

        // ---- Supply + intake ----
        if (feedReverse) {
            supplyPid.reset();
            supplyTargetRpm = 0;
            supplyPower = -1.0;
            intakePower = -1.0;
        } else {
            if (!feedIn) {
                supplyTargetRpm = 0;
            } else if (shooting) {
                if (Double.isNaN(feedStartRevs)) feedStartRevs = supplyRevs;
                feedFinishing = supplyRevs - feedStartRevs >= gains.feedFinishRevs;
                supplyTargetRpm = feedFinishing ? gains.feedFinishRpm : feedRpmFor(targetRpm);
            } else {
                supplyTargetRpm = gains.collectRpm;
            }
            if (supplyTargetRpm <= 0 && !feedIn) {
                supplyPid.reset();
                supplyPower = 0; // BRAKE holds the balls
            } else {
                supplyPower = clip(supplyPid.update(supplyTargetRpm, supplyRpm, dt) * comp,
                        gains.supplyMinPower, 1.0);
            }
            intakePower = feedIn ? 1.0 : 0;
        }
        if (!(shooting && feedIn && !feedReverse)) {
            feedStartRevs = Double.NaN;
            feedFinishing = false;
        }
    }

    /**
     * Start-of-burst supply speed at this target: feedRpm up to feedSlowFrom, feedRpmHigh at
     * feedHighTarget and above; in between, the time between balls, 1 / feed speed, changes
     * linearly with the target.
     */
    public double feedRpmFor(double targetRpm) {
        if (targetRpm <= gains.feedSlowFrom || gains.feedHighTarget <= gains.feedSlowFrom) {
            return gains.feedRpm;
        }
        // Not extrapolated past feedHighTarget: a very slow supply stalls against the ball queue.
        double f = Math.min(1.0, (targetRpm - gains.feedSlowFrom) / (gains.feedHighTarget - gains.feedSlowFrom));
        double gap = 1 / gains.feedRpm + f * (1 / gains.feedRpmHigh - 1 / gains.feedRpm);
        return Math.max(50, 1 / gap);
    }

    /** Copies the PID gains (which live tuning changes in shooterPid / supplyPid) back into gains. */
    public void syncGains() {
        gains.shooterKP = shooterPid.kP;
        gains.shooterKI = shooterPid.kI;
        gains.shooterKD = shooterPid.kD;
        gains.shooterKF = shooterPid.kF;
        gains.supplyKP = supplyPid.kP;
        gains.supplyKI = supplyPid.kI;
        gains.supplyKD = supplyPid.kD;
        gains.supplyKF = supplyPid.kF;
    }

    public void reset() {
        shooterPid.reset();
        supplyPid.reset();
        shooterPower = supplyPower = intakePower = supplyTargetRpm = 0;
        ready = false;
        kicking = false;
        feedFinishing = false;
        feedStartRevs = Double.NaN;
    }

    private static double clip(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
