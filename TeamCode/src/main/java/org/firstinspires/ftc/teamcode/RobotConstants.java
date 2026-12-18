package org.firstinspires.ftc.teamcode;

/**
 * FTC 33541 - every hardware name and tuning number lives here.
 *
 * Hardware names must match the robot configuration on the Driver Station exactly.
 * Fields are public static (not final): when the robot starts, the saved shooter settings
 * (tuning/ShooterGainStore) and the flywheel model's PIDF gains are written into them.
 */
public class RobotConstants {

    // ---------------------------------------------------------------- hardware names
    // These 3 motors are the ONLY devices the code uses (no drivetrain, no IMU, no servos).
    // They must match the Driver Station configuration exactly (case-sensitive).
    public static final String INTAKE  = "intake";
    public static final String SUPPLY  = "supply";
    public static final String SHOOTER = "shooter";

    // ---------------------------------------------------------------- motor directions
    // Flip these if a mechanism spins the wrong way.
    public static boolean REVERSE_INTAKE  = true;
    public static boolean REVERSE_SUPPLY  = false;
    public static boolean REVERSE_SHOOTER = true;

    // ---------------------------------------------------------------- intake / supply
    public static double INTAKE_POWER  = 1.0;
    public static double OUTTAKE_POWER = -0.8;
    /** Supply feed power before battery compensation (1 = full). */
    public static double SUPPLY_FEED_POWER = 1.0;
    /**
     * Constant supply speed (17 Dec 2026): the supply feeds as if the battery were always this
     * many volts, so every pollen is pushed into the flywheel at the same speed on a full or a
     * tired battery. Power = SUPPLY_FEED_POWER * SUPPLY_CONST_VOLTS / smoothed battery, at most 1:
     * about 0.92 at 13.1 V, 1.0 at 12 V and below. 0 = off (plain full power).
     */
    public static double SUPPLY_CONST_VOLTS   = 12.0;
    public static double SUPPLY_REVERSE_POWER = -0.6;

    // ---------------------------------------------------------------- shooter
    /** Encoder ticks per output revolution. goBILDA 6000rpm (1:1) = 28. */
    public static double SHOOTER_TICKS_PER_REV = 28.0;
    /** Flywheel:motor speed ratio. CAD: 10T sprocket -> 10T sprocket = 1.0. */
    public static double SHOOTER_GEAR_RATIO = 1.0;

    /** Shooting speeds: gamepad 1 A and Y (saved; the A speed is what the team shoots with). */
    public static double SHOOTER_NEAR_RPM = 5000;
    public static double SHOOTER_FAR_RPM  = 4200;
    public static double SHOOTER_AUTO_RPM = 5000;
    public static double SHOOTER_MAX_RPM  = 6000;
    public static double SHOOTER_RPM_STEP = 50;

    /**
     * Right trigger pressed with the shooter on: wait this long (s), then the supply feeds.
     * Only without the aimed burst (BURST_AIMED off or MODEL_CONTROL off): the aimed burst waits
     * until the flywheel holds pollen 1's start speed instead.
     */
    public static double BURST_SPINUP_DELAY = 0.5;

    /** Shooter is "ready" when within this many RPM of the target (status / rumble only). */
    public static double SHOOTER_TOLERANCE_RPM = 75;
    /** ...and has stayed there for this long (seconds). */
    public static double SHOOTER_SETTLE_TIME = 0.10;

    // PIDF on flywheel RPM, output = motor power at NOMINAL_VOLTAGE. With MODEL_CONTROL these
    // are computed from the flywheel model; the values here are only the fallback.
    public static double SHOOTER_KP = 0.0009;
    public static double SHOOTER_KI = 0.0;
    public static double SHOOTER_KD = 0.0;
    public static double SHOOTER_KF = 1.0 / 5800.0;
    public static double SHOOTER_KS = 0.02;

    /** Feedforward is scaled by NOMINAL_VOLTAGE / battery voltage so shots stay consistent. */
    public static double NOMINAL_VOLTAGE = 12.0;

    // ---------------------------------------------------------------- shooter physics (from CAD)
    // "Car Copy 1.step", assembly "Shooter <1>": goBILDA 5203-2402-0001 (6000 RPM, 1:1) ->
    // 10T/10T sprockets -> 8mm REX shaft carrying a goBILDA 3628-0014-0060 steel flywheel
    // (60mm, 115g, 551 g*cm^2) + a 50mm OD / 46mm ID x 96mm roller tube + 2 end hubs.
    // Inertia: flywheel 551 + tube ~205 (printed) + hubs ~100 + shaft/sprockets/rotor ~50.
    //
    // 17 Dec 2026 CAD ("Car Copy 1 (1).step"): same roller, flywheel, motor and sprockets, so
    // the inertia and the motor model below are unchanged. What moved:
    //  - Push wheel at the supply exit: 3 x 48mm wheels on their own shaft, turned 1:1 by two
    //    30T MOD 0.8 gears, level with the front 48mm wheel stack, 67mm apart: each pollen is
    //    squeezed ~4mm between two driven wheels and goes straight up through the 4in plate hole.
    //  - Shooter roller 26mm higher and 17.5mm further forward, motor below/behind it. The pollen
    //    meets the roller almost head-on (22mm off its axis) and is squeezed against the front
    //    cross-bar ~3.5mm; it leaves at roughly 60 deg up. The roller and the bar both carry the
    //    dotted anti-slip fabric, so the pollen rolls along the bar and leaves at about half the
    //    roller's surface speed, with topspin.
    /** Total spinning inertia at the flywheel shaft, g*cm^2. */
    public static double SHOOTER_INERTIA_GCM2 = 950;
    /** goBILDA 5203 bare motor @12V: free speed, stall torque (N*m), stall / free current (A). */
    public static double MOTOR_FREE_RPM = 6000;
    public static double MOTOR_STALL_TORQUE_NM = 0.144;
    public static double MOTOR_STALL_AMPS = 9.2;
    public static double MOTOR_FREE_AMPS = 0.25;
    /** Chain + bearing losses: real free speed = this x motor free speed. */
    public static double SHOOTER_DRIVE_EFFICIENCY = 0.97;
    /**
     * With power below what holds the speed, the hub does NOT brake (FLOAT): the flywheel only
     * coasts down, dw/dt = -(w - floor) / tau. Measured 16 Dec 2026: tau 1.65 s, floor 500 rpm
     * (driving tau is only 0.34 s). So slowing down is ~5x slower than speeding up.
     */
    public static double SHOOTER_COAST_TAU = 1.65;
    public static double SHOOTER_COAST_FLOOR_RPM = 500;

    // ---------------------------------------------------------------- model-based control
    /**
     * true: the flywheel model (control/FlywheelModel) sets kF / kS / kP, and during a burst the
     * BurstController sets the power (start speed from the scoring window, full power for pollen
     * 2-4). Gamepad 1 X toggles. false = plain PIDF with the saved gains.
     */
    public static boolean MODEL_CONTROL = true;
    /** Desired closed-loop time constant (s) for normal speed holding: sets kP. */
    public static double SHOOTER_RESPONSE_TAU = 0.07;
    public static double MODEL_KP_MIN = 0.0002;
    public static double MODEL_KP_MAX = 0.003;
    /**
     * Flywheel model dw/dt = A*u*(V/12) - B*w/1000 - C (rpm/s), saved. Changed ONLY by the
     * shooter calibration ("33541 Shooter Test + Log" / "33541 Calibrate from latest log").
     * 0 = use the CAD prior.
     */
    public static double MODEL_A = 0, MODEL_B = 0, MODEL_C = 0;

    // ---------------------------------------------------------------- bursts
    public static int BALLS_PER_BURST = 4;
    /**
     * START BOOST: for a preset with no scoring window yet (no IN reported), the flywheel is spun
     * this much ABOVE the target during the spin-up wait, so pollen 1 leaves at target + boost.
     * Pollen 2-4 come ~80 ms apart at FULL power and can't be sped up any other way; each 100 rpm
     * of boost gives pollen 2 ~+80, pollen 3 ~+65, pollen 4 ~+50 (simulated at target 5000:
     * boost 0 -> 5003 4647 4391 4189, boost 400 -> 5388 4949 4617 4354). Saved.
     * Once the preset has a window, the window plans the start speed instead.
     */
    public static double BURST_START_BOOST_RPM = 400;
    /**
     * Time (s) from one pollen to the next. Used only for a preset with no window yet: pollen 2-4
     * then get the power that brings the flywheel back to the target by this long after the last
     * pollen. Set by the shooter calibration (median gap in its log); saved.
     */
    public static double BURST_GAP_S = 0.20;
    /**
     * Waits in a burst (17 Dec 2026, push wheel): the supply stops for a moment so the flywheel
     * climbs back up (~2000 rpm/s at full power) before the next pollen.
     *   pollen 3: BURST_EACH_PAUSE_S, starting BURST_LAST_PAUSE_DELAY_S after pollen 1's hit
     *             (pollen 2 is already in the push wheel then, pollen 3 still in the supply).
     *             +50-100 rpm for pollen 3 and 4. Fixed: longer waits stranded pollen 4.
     *   pollen 4: from BURST_LAST_PAUSE_DELAY_S after pollen 2's hit (about when pollen 3 reaches
     *             the wheel) until BURST_LAST_PAUSE_S after pollen 3's hit; that last part is
     *             stretched on a weak battery (BATTERY_BASE_V). 0.08 s made pollen 4 ~340 rpm
     *             faster than pollen 3 and it caught pollen 3 in the air.
     * 0 = no wait.
     */
    public static double BURST_EACH_PAUSE_S       = 0.05;
    public static double BURST_LAST_PAUSE_S       = 0.04;
    public static double BURST_LAST_PAUSE_DELAY_S = 0.04;
    /**
     * Battery-dynamic pollen 4 wait (17 Dec 2026): BURST_LAST_PAUSE_S is the wait on a battery of
     * this voltage. On a lower battery the flywheel recovers slower, so the wait lasts until the
     * flywheel reaches the speed the base battery would reach (flywheel model), at most
     * BATTERY_WAIT_MAX times longer. 0 = off (fixed wait).
     */
    public static double BATTERY_BASE_V   = 14.0;
    public static double BATTERY_WAIT_MAX = 2.0;
    /**
     * Battery-dynamic start speed (17 Dec 2026): on a high battery the motor pushes harder while
     * the pollen touches the wheel (pollen 1-2 went HIGH at 13.75 V with speeds that went IN at
     * ~13.2 V). Above BATTERY_START_REF_V the start speed is lowered this many rpm per volt.
     * 0 = off.
     */
    public static double BATTERY_START_RPM_PER_V = 180;
    public static double BATTERY_START_REF_V     = 13.2;
    /**
     * Late-pollen speed cap (17 Dec 2026): pollen 2-4 are shot at full power, so while one is
     * late the flywheel keeps speeding up and the late pollen left ~400 rpm fast. While waiting
     * for pollen 2/3/4 the flywheel never goes above these speeds (index = pollen - 1; 0 = no cap).
     * Base: 42 on-time 4-of-4 bursts of 17 Dec, exit mean / max p2 4477 / 4629, p3 4289 / 4414,
     * p4 4628 / 4757. Cap = base max + ~40 (one speed step), so on-time pollen never feel it.
     */
    public static double[] LATE_CAP_RPM = {0, 4670, 4460, 4800};

    /**
     * AIMED BURST (18 Dec 2026, with MODEL_CONTROL). The 17 Dec burst shot pollen 3 and 4 whenever
     * the supply brought them (short fixed stops). They left 600-850 rpm below pollen 1, at a speed
     * that changed with the battery and the timing. 17 Dec evening, 31 reported bursts: pollen 3
     * 18 LOW / 11 IN, pollen 4 22 LOW / 7 IN. Now every pollen has an AIM SPEED (the scoring
     * window's best speed for that pollen) and the supply waits until the flywheel will be there:
     *   start     the supply starts once the flywheel holds pollen 1's start speed: within
     *             BURST_READY_TOL_RPM for BURST_READY_SETTLE_S. After BURST_READY_MAX_S it starts anyway.
     *   pollen 2  comes ~80 ms after pollen 1, whatever the supply does (it is already in the push
     *             wheel), so the start speed is planned for pollen 1 and 2 together.
     *   pollen 3  the supply stops BURST_LAST_PAUSE_DELAY_S after pollen 1's hit. It restarts when
     *             the flywheel model says the flywheel will be at pollen 3's aim as pollen 3 touches
     *             it, FEED_LEAD3_S later.
     *   pollen 4  the supply runs BURST_STOP2_AFTER_S (pollen 3 goes into the push wheel, pollen 4
     *             not yet), stops, then restarts the same way for pollen 4 (FEED_LEAD4_S) once
     *             pollen 3 is out. Pollen 3 not seen BURST_P3_PUSH_AGAIN_S after its restart: one
     *             more push of BURST_P3_PUSH_S. Not seen BURST_P3_MISSING_S after it: gone.
     * Counting: pollen 3 / 4 can only come after the supply restarted for them. A hit before that
     * is a pollen counted twice, or pollen 3 pressed against pollen 2 (17 Dec: 5 of 58 bursts);
     * that burst then teaches only pollen 1 (its count may be one behind). So does a burst that
     * ends with fewer than 4 counted (pollen 3 right behind pollen 2 can look like one hit).
     * Pollen 3 / 4 aim at least BURST_HEADROOM_RPM below the full-power speed on this battery, so
     * the flywheel gets there in time and can hold it; a late pollen finds the flywheel held at its
     * aim. Pollen 1 (the start speed, held before the supply starts) may go up to
     * BURST_START_HEADROOM_RPM below it: pollen 2 leaves ~550 rpm below pollen 1, so a higher
     * pollen 1 lifts pollen 2 too. Simulation (96 seeds x 120 bursts), 150 against 300: 12.6 V
     * 2.64 against 2.49 IN per burst (pollen 2 IN 25% against 10%), 13.0 V 2.82 against 2.80,
     * 13.4 V 2.85 against 2.84, the same burst time.
     * Physics simulation (54 real bursts of 17 Dec for timing, 118 reported pollen for landing):
     * see README-33541.md. false = the 17 Dec burst (fixed stops, LATE_CAP_RPM).
     */
    public static boolean BURST_AIMED = true;
    /** BURST_AIMED as built. TeleOp, Shooter Test and Auto start every run from it, so the old burst
     *  picked with dpad left in one TeleOp run never carries over to the next OpMode. */
    public static final boolean BURST_AIMED_AS_BUILT = BURST_AIMED;
    public static double BURST_HEADROOM_RPM   = 300;
    public static double BURST_START_HEADROOM_RPM = 150;
    /** Aims of pollen 3 / 4: the lowest speed within this much chance-to-go-IN of the best. */
    public static double BURST_AIM_SLACK      = 0;
    public static double BURST_READY_TOL_RPM  = 45;     // one speed step is 43 rpm
    public static double BURST_READY_SETTLE_S = 0.06;
    public static double BURST_READY_MAX_S    = 3.0;
    public static double BURST_STOP2_AFTER_S  = 0.08;
    /** Longest supply stop before pollen 3 / 4 (s): then the supply restarts whatever the speed. */
    public static double BURST_RELEASE_MAX_S  = 0.9;
    /**
     * Supply restart -> that pollen touches the flywheel (s). 17 Dec logs: after a restart pollen 3
     * was detected 135 +- 20 ms later, pollen 4 150-190 ms, each ~50 ms after it touched.
     * Too short is safe: the pollen then finds the flywheel already held at its aim.
     */
    public static double FEED_LEAD3_S = 0.08;
    public static double FEED_LEAD4_S = 0.12;
    /**
     * Late pollen 3 (17 Dec logs: 5 of 53 bursts came 50-180 ms later than the usual ~135 ms
     * after the restart). Not seen this long after its restart: one more short push, too short
     * to bring pollen 4 in too. Not seen after BURST_P3_MISSING_S: gone, on to pollen 4.
     */
    public static double BURST_P3_PUSH_AGAIN_S = 0.20;
    public static double BURST_P3_PUSH_S       = 0.04;
    public static double BURST_P3_MISSING_S    = 0.45;

    /**
     * NONSTOP FEED: how FTC 16010 Astra Machina runs this mech (Behind the Bot, FUN Robotics
     * Network, 11 Nov 2026). The flywheel holds one speed with their "fusion" controller: full
     * power when far below it, feedforward (kS + kV) plus a small P near it - what the aimed burst
     * already does for pollen 1. Once the flywheel is there, the transfer feeds every pollen
     * without stopping. Our one speed is the aimed burst's pollen 1 start speed (from the scoring
     * window), not the A speed: pollen 1 at 4971+ rpm went HIGH 21 of 28 times on 17 Dec. Gamepad 1 dpad right switches to it in TeleOp and Shooter Test (every run
     * starts with the aimed burst). Its reports are scored but not learned: another burst shape.
     * Our flywheel loses ~550 rpm per pollen and needs ~0.5 s to win it back. At full supply
     * speed, pollen 3 and 4 hit at ~3900 / 3600 rpm: the simulation gives 1.2 IN per burst against
     * 2.8 for the aimed burst. So the supply slows to SUPPLY_NONSTOP_SLOW x its speed at pollen 1's
     * hit and never stops; pollen 3 and 4 come ~0.6 s apart. The aimed burst's supply stops are
     * where pollen 4 stuck on 18 Dec (4 of 10 bursts). It needs a supply that still moves pollen
     * this slowly. Simulation (README-33541.md, 13.0 V): 12% gives 2.76 IN per burst against 2.79
     * and reaches pollen 4 0.17 s sooner; 20% 2.39, 15% 2.72, 10% 2.74, 8% 2.66.
     */
    public static boolean BURST_NONSTOP = false;
    public static double SUPPLY_NONSTOP_SLOW = 0.12;

    /**
     * FAST BURST (team goal, 18 Dec 2026: the 4 pollen preloaded in the supply all shot within
     * 0.4 s of the trigger). The aimed burst takes ~1.4 s (18 Dec logs, medians: 0.17 s until the
     * flywheel holds its start speed, 0.16 s to pollen 1, then 0.56 s and 0.44 s supply stops so the
     * flywheel wins back speed for pollen 3 and 4). The fast burst has none of that: spin up with
     * A / Y first (it rumbles when ready); the supply starts at the trigger once the flywheel is
     * within FAST_GO_TOL_RPM of its start speed, runs at full power and never stops or slows, and
     * the flywheel gets full power all burst. Start speed = the A / Y speed, at most
     * FAST_START_HEADROOM_RPM below full power on this battery. The price: each pollen takes ~550
     * rpm and the flywheel wins back only ~100 rpm in the ~80 ms to the next, so pollen 2-4 leave
     * slower than pollen 1 (README-33541.md, "Fast burst"). Its reports are scored, not learned
     * (another burst shape). Gamepad 1 dpad right: aimed -> nonstop -> fast -> aimed. Every TeleOp run
     * starts aimed: simulated, the fast burst gets all 4 IN in ~0% of bursts (aimed: 7-20%).
     */
    public static boolean BURST_FAST = false;
    public static double FAST_START_HEADROOM_RPM = 60;
    public static double FAST_GO_TOL_RPM = 120;
    /** Fast burst: the supply at full power, without SUPPLY_CONST_VOLTS's slow-down on a charged battery. */
    public static boolean FAST_SUPPLY_FULL_POWER = true;
    /** Auto shoots its preload with the fast burst (false: the aimed burst). */
    public static boolean AUTO_FAST = false;

    // ---------------------------------------------------------------- shot detection
    // Pollen detection (tuning/PollenDetector): flywheel speed MISSING vs the model's prediction.
    // Measured 16 Dec 2026: one pollen takes ~350-450 rpm, pollen come ~75 ms apart.
    /** Missing RPM within 20 ms that starts a hit / ends it. */
    public static double SHOT_ON_RPM       = 130;
    public static double SHOT_OFF_RPM      = 60;
    /** The measured RPM must really fall this much (hub steps are 42.9 rpm; 120 let noise in). */
    public static double SHOT_MIN_FALL_RPM = 160;
    /** A hit longer than this (s) is two pollen run together. */
    public static double SHOT_SPLIT_S      = 0.10;
    /** Two pollen never start closer than this (s); measured gaps are 0.06-0.09 s. */
    public static double SHOT_MIN_GAP_S    = 0.055;
    /**
     * Double count (17 Dec 2026, push wheel): a hit less than SHOT_DOUBLE_GAP_S after the last
     * one, leaving within SHOT_DOUBLE_RPM of it, is the same pollen still dragging the wheel.
     * Push-wheel logs: all 4 double counts were 56-59 ms / 43-86 rpm; real pollen that close
     * always left 214-600 rpm slower. A double count shifted every pollen after it by one
     * (waits on the wrong pollen, burst ended early, report matched to the wrong speeds).
     */
    public static double SHOT_DOUBLE_GAP_S = 0.065;
    public static double SHOT_DOUBLE_RPM   = 100;
    /** The hub's velocity reacts this late (s) to a power change (~50 ms average). */
    public static double SHOT_SENSOR_LAG   = 0.03;
    /** A hit only counts if the supply was feeding within this many seconds. */
    public static double SHOT_FEED_WINDOW  = 0.5;

    // ---------------------------------------------------------------- autonomous
    /**
     * true: Auto shoots its preload with the TeleOp burst (FeedControl + BurstController, so the
     * aimed burst), its trigger held from the start: the flywheel spins up from rest to the start
     * speed, then the supply runs with the burst's stops. Auto stops once 4 pollen are counted, or
     * AUTO_FEED_TIME after the supply started (fewer preloaded). The speeds come from the scoring
     * window for SHOOTER_AUTO_RPM's preset (5000 = A, the TeleOp near shot), so this is right when
     * Auto shoots from the TeleOp spot.
     * false: fixed times, AUTO_SPINUP_TIME of spin-up to SHOOTER_AUTO_RPM, then AUTO_FEED_TIME of
     * feeding (the flywheel's own speed control, no stops).
     */
    public static boolean AUTO_BURST = true;
    public static double AUTO_SPINUP_TIME = 1.5;
    public static double AUTO_FEED_TIME   = 3.0;
}
