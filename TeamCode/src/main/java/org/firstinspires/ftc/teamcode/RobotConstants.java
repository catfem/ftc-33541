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
    // These 7 motors and the servo "ballin" are the ONLY devices the code uses (no IMU, no other servos).
    // They must match the Driver Station configuration exactly (case-sensitive).
    public static final String INTAKE  = "intake";
    public static final String SUPPLY  = "supply";
    public static final String SHOOTER = "shooter";
    // Mecanum drive. Optional: missing from the configuration = no driving, the rest still works.
    public static final String FRONT_LEFT  = "LF";
    public static final String FRONT_RIGHT = "RF";
    public static final String BACK_LEFT   = "LB";
    public static final String BACK_RIGHT  = "RB";
    // Ball gate servo: a brake against pollen overflowing while intaking (subsystems/BallGate).
    public static final String BALLIN = "ballin";
    /** ballin position at init and while the shooter is off (closed: the brake). */
    public static double BALLIN_BRAKE = 0.16;
    /** ballin position while the shooter is on (open: pollen can go through). */
    public static double BALLIN_OPEN  = 0.0;

    // ---------------------------------------------------------------- motor directions
    // Flip these if a mechanism spins the wrong way.
    public static boolean REVERSE_INTAKE  = true;
    public static boolean REVERSE_SUPPLY  = false;
    public static boolean REVERSE_SHOOTER = true;
    /** Drive: goBILDA mecanum usually needs the left side reversed. Flip if a side drives backwards. */
    public static boolean REVERSE_LEFT_DRIVE  = true;
    public static boolean REVERSE_RIGHT_DRIVE = false;

    // ---------------------------------------------------------------- drive
    /** Drive speed while gamepad 1 left bumper is held (slow mode, for lining up a shot). */
    public static double DRIVE_SLOW_SCALE = 0.35;
    /** Stick values smaller than this count as 0 (worn sticks don't creep the robot). */
    public static double STICK_DEADBAND   = 0.05;

    // ---------------------------------------------------------------- intake / supply
    public static double INTAKE_POWER  = 1.0;
    public static double OUTTAKE_POWER = -0.8;
    /** Supply power while feeding (1 = full). No battery slow-down, no stops, no slow feed. */
    public static double SUPPLY_FEED_POWER = 1.0;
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
     * Only with MODEL_CONTROL off: otherwise the burst waits until the flywheel holds pollen 1's
     * start speed instead.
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
    //
    // 19 Dec 2026 CAD ("Car.step", the build that fixes the wobble and the random shots). Same
    // roller, flywheel, motor and 10T:10T chain (model and inertia unchanged). What changed:
    //  - Shooter roller 15mm further back and 26mm LOWER (axis y 67 / z 266 mm, was 52 / 292),
    //    motor now ABOVE it; new solid shooter side plates (no lightening pockets) = the wobble fix.
    //  - Push wheel 2mm closer to the front stack (centres 113mm apart, was 115): each pollen is
    //    squeezed ~6mm at the supply exit (was ~4mm).
    //  - Push wheel now DRIVEN: a 10T:10T chain from the front stack's shaft to the 30T:30T gear
    //    pair (was free). Push wheel and front stack turn at the same speed, so the supply holds
    //    or moves every pollen; nothing slips through on its own = the random-feed fix.
    //  - In the CAD the lower roller pinches the pollen against the FRONT STACK (the supply's top
    //    48mm gecko wheels, 30A; the lower stacks are 15A), ~4.3mm squeeze, instead of against the
    //    cross-bar (now 0.4mm). If the moving front stack (~2.9 m/s at 12 V) added to the shot, the
    //    scoring speeds would have dropped ~1100 rpm. THE LOGS SAY THEY DID NOT: the 26 bursts
    //    reported on 19 Dec (01:47-02:04, this build) score at ~4280-4600 rpm true speed (read:
    //    ~4330-4630), where the 18 Dec build scored from ~4320. So the stack adds little or nothing.
    //  - Those reports: pollen 1 HIGH 21 of 26 at 4629-5057, pollen 4 LOW 15 of 18 at 3986-4329
    //    (never IN), the flywheel losing ~674 rpm from pollen 1 to 4 in the nonstop burst. About a
    //    quarter of the pollen land at random whatever the speed (the fit: 27%). Shooter Test
    //    calibration 19 Dec 01:54: A 12281, B 2563, C 158.6 (full power ~4730 rpm at 12 V).
    //
    // 19 Dec 2026 evening CAD ("Car (1).step", 17:01): ONLY the shooter's front cross-bar ("Part 4")
    // changed (a sprocket and a bearing just turned on their shafts). Its face toward the roller now
    // stands 13 deg from vertical (was 30), 1mm closer at the bottom and 8mm at the top: a pollen
    // presses on it over ~30mm of its path, up to 2.3mm squeeze (was 8mm at 0.4mm, a kiss). The
    // roller, flywheel, motor and chain are unchanged (model and inertia unchanged). The 2D contact
    // model (tools/physim/exit2d.py, 54 sets of pollen / grip unknowns) says the pollen now leaves
    // pressed between the roller and the bar: launch ~16 deg steeper (median 68 -> 84 deg, steeper
    // in every case), ~6% faster at the same roller speed, ~23 rpm more lost per pollen. So the
    // 19 Dec scoring window probably moved. Tried 19 Dec 17:34 (all LOW at full power); the team
    // then put the old cross-bar back and kept the fresh window ("dec19b", 4/4).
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
     * pollen (never above the start speed). Set by the shooter calibration (median gap in its
     * log); saved.
     */
    public static double BURST_GAP_S = 0.20;
    /**
     * Battery-dynamic start speed (17 Dec 2026): on a high battery the motor pushes harder while
     * the pollen touches the wheel (pollen 1-2 went HIGH at 13.75 V with speeds that went IN at
     * ~13.2 V). Above BATTERY_START_REF_V the start speed is lowered this many rpm per volt.
     * 0 = off.
     */
    public static double BATTERY_START_RPM_PER_V = 180;
    public static double BATTERY_START_REF_V     = 13.2;
    /**
     * NO SUPPLY STOPS, NO SLOW FEED (18 Dec 2026, team decision). Once the flywheel holds pollen 1's
     * start speed (within BURST_READY_TOL_RPM for BURST_READY_SETTLE_S; after BURST_READY_MAX_S it
     * starts anyway), the supply runs at full power until the trigger is released, and the 4
     * pollen go ~65-90 ms apart (~0.3-0.45 s trigger -> pollen 4). Each pollen takes ~550 rpm and
     * the flywheel wins back only ~100 rpm before the next, so pollen 2-4 leave slower than pollen
     * 1. The scoring window (ShotWindow.plan) picks the start speed with the most pollen expected
     * IN. Pollen 1 may go up to BURST_START_HEADROOM_RPM below the full-power speed on this battery.
     * The aimed burst (supply stops before pollen 3 and 4, ~1.7 s), the 17 Dec burst (short fixed
     * stops) and the 12% nonstop feed were removed; they are in the git history (README-33541.md).
     */
    public static double BURST_START_HEADROOM_RPM = 150;
    public static double BURST_READY_TOL_RPM  = 45;     // one speed step is 43 rpm
    public static double BURST_READY_SETTLE_S = 0.06;
    public static double BURST_READY_MAX_S    = 3.0;
    /**
     * Shooter on, trigger not held: the flywheel waits AT pollen 1's start speed (not the A / Y
     * speed), so the supply starts the moment the trigger is pulled. 18 Dec robot log (23:50, this
     * burst): the supply waited 134-395 ms after the trigger while the flywheel coasted down from
     * ~4900 (A speed) to the start speed (~4750). false = hold the A / Y speed until the trigger.
     */
    public static boolean SHOOTER_WAIT_AT_START = true;
    /**
     * PER-POLLEN SPEED CONTROL (19 Dec 2026, team request: "the start speed is too fast so pollen
     * 2-4 can't go in"). Every pollen gets ITS OWN aim speed (the scoring window's best speed for
     * that pollen, ShotWindow.planPerPollen, plus its trim POLLEN_TRIM_RPM; no window yet: the A /
     * Y speed plus the trim). Pollen 1 waits at its aim as before. After each pollen's hit the
     * supply holds the next one until the flywheel model says the flywheel will be at that
     * pollen's aim (within POLLEN_TOL_RPM) when it touches the roller, POLLEN_LEAD_S after the
     * supply restarts; then the supply runs until that pollen's hit. When the flywheel is already
     * there the supply does not stop at all.
     * Why this works on the 19 Dec build and did not on 17 Dec: the push wheel is now driven
     * (chain from the front stack + 30T:30T gears), so a stopped supply really holds the next
     * pollen; on 17 Dec pollen 2 came ~80 ms after pollen 1 whatever the supply did.
     * Why it is needed: the window is only ~320 rpm wide (4280-4600) and the nonstop burst loses
     * ~674 rpm over 4 pollen. Near 4450 the motor is close to its top speed, so at full power it
     * wins back only ~1000 rpm/s: ~70-100 rpm in the 70-97 ms between pollen, against 180-290
     * that each pollen takes. Simulated (19 Dec fit): 2.1-2.2 IN per burst vs 1.2-1.4 nonstop.
     * false = the 18 Dec burst (supply at full power, no stops; only pollen 1's speed is chosen).
     */
    public static boolean BURST_PER_POLLEN = true;
    /**
     * Per-pollen trim (rpm) added to each pollen's aim: gamepad 2 dpad left / right picks the
     * pollen, dpad up / down changes it by POLLEN_TRIM_STEP. Saved (pollenTrim1-4). It is the
     * driver's setting, not learned: the reports still teach the scoring window with the
     * speeds the pollen really left at.
     */
    public static double[] POLLEN_TRIM_RPM = {0, 0, 0, 0};
    public static double POLLEN_TRIM_STEP = 25;
    /** A held pollen is let go when the flywheel will be within this of its aim on arrival. */
    public static double POLLEN_TOL_RPM = 60;
    /**
     * Which build's scoring window the robot learns and aims with (ShotWindow). Its reports are
     * saved in FIRST/settings/33541_shooter_window_<build>.txt. "dec19" = the 19 Dec build: the 26
     * analyzed bursts of 19 Dec (SEED_19DEC) plus the team's reports. Any other name starts a
     * FRESH window from that build's own reports only (no seed; until there are reports each
     * pollen aims at the A / Y speed plus its trim, until the first reported IN). Change it when
     * the shot itself changes; the old file stays on the hub.
     * "dec19b" since 19 Dec 2026 evening: a fresh window, made for the new cross-bar. The team then
     * put the OLD cross-bar back and kept this window: tuned from their reports it scores 4/4
     * every time (team, 19 Dec ~18:00; log: aims 4407 / 4357 / 4347 / 4357, the 19 Dec window
     * would aim pollen 2-4 at 4486 / 4466 / 4576). Backup of that state: git tag
     * robot-works4of4-dec19b, hub settings *.works4of4_dec19b.
     */
    public static String SHOT_WINDOW_BUILD = "dec19b";
    /**
     * Supply restart -> the held pollen touches the roller (s), per pollen: [1] = pollen 2, [2] =
     * pollen 3, [3] = pollen 4 ([0] unused). The hold ends when the flywheel will be at the aim
     * this long after the restart. Measured 19 Dec 2026 17:50 (old cross-bar, 4/4 tune, touch =
     * hit seen - 45 ms): median 91 / 51 / 125 ms, and the flywheel sat at its aim a median 42 /
     * 46 / 65 ms before the touch (~150 ms per burst of waiting at the aim).
     * 19 Dec 18:23 (new Shooter Test, screws fixed): 104 / 41 / 124 ms, at its aim 27 / 9 / 36 ms
     * before the touch. Simulated {0, 0.095, 0.037, 0.11}: 41-94 ms shorter burst, IN per burst
     * -0.11 to +0.15 depending on how much the travel varies (README "Where the burst time goes").
     * Set 19 Dec 2026 evening (team: "Set and install"); before: {0, 0.06, 0.06, 0.06}.
     */
    public static double[] POLLEN_LEAD_S = {0, 0.095, 0.037, 0.11};
    /** After a hit, the speed reading (a 50 ms average) still falls this long: wait it out (s). */
    public static double POLLEN_DROP_S = 0.03;
    /** Never hold one pollen longer than this (s): flywheel can't get there (battery, rubbing). */
    public static double POLLEN_WAIT_MAX_S = 0.6;
    /** Pollen 2-4 aim at most this far below the full-power speed now, so the flywheel gets there. */
    public static double POLLEN_HEADROOM_RPM = 200;
    /**
     * Stop the supply as soon as the pollen being shot LIKELY touches the roller
     * (PollenDetector.isTouchLikely, ~20-30 ms after the touch), not when its hit is sure (~50 ms):
     * the next pollen then stays back. 19 Dec test (39 bursts): the supply stopped a median 61 ms
     * after the touch and 28 of 105 pollen 2-4 came in during the hold anyway (they left ~4100-4330,
     * IN 52%; held ones IN 66%); when it happened to stop within 40 ms, 1 of 19 did, and the pollen
     * being shot still went IN 13 of 14. Replayed on the real logs: 173 of 183 touches flagged, a
     * median 18 ms (up to ~80) before the sure hit, 3 false flags in ~105 bursts.
     */
    public static boolean POLLEN_EARLY_STOP = true;
    /** Early stop and no sure hit within this (s): not a pollen, the supply runs on. */
    public static double POLLEN_STOP_CONFIRM_S = 0.10;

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
    /**
     * Early touch (PollenDetector.isTouchLikely): the missing speed in 20 ms passes SHOT_TOUCH_ON_RPM
     * and the RPM has fallen SHOT_TOUCH_FALL_RPM (2 speed steps) under its last-80-ms high. Seen
     * ~20-30 ms after the pollen touches; a sure hit (SHOT_ON_RPM, SHOT_MIN_FALL_RPM) ~50 ms after.
     */
    public static double SHOT_TOUCH_ON_RPM   = 40;
    public static double SHOT_TOUCH_FALL_RPM = 85;
    /** A hit only counts if the supply was feeding within this many seconds. */
    public static double SHOT_FEED_WINDOW  = 0.5;

    // ---------------------------------------------------------------- autonomous
    /**
     * true: Auto shoots its preload with the TeleOp burst (FeedControl + BurstController), its
     * trigger held from the start: the flywheel spins up from rest to the start speed, then the
     * supply runs at full power with no stops. Auto stops once 4 pollen are counted, or
     * AUTO_FEED_TIME after the supply started (fewer preloaded). The start speed comes from the
     * scoring window for SHOOTER_AUTO_RPM's preset (5000 = A, the TeleOp near shot), so this is
     * right when Auto shoots from the TeleOp spot.
     * false: fixed times, AUTO_SPINUP_TIME of spin-up to SHOOTER_AUTO_RPM, then AUTO_FEED_TIME of
     * feeding (the flywheel's own speed control).
     */
    public static boolean AUTO_BURST = true;
    public static double AUTO_SPINUP_TIME = 1.5;
    public static double AUTO_FEED_TIME   = 3.0;
}
