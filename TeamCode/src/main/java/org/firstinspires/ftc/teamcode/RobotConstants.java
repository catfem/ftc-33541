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
    // These 7 motors, the servo "ballin", the goBILDA Pinpoint (found by its type; configured as
    // "pinpoint", Control Hub I2C bus 1) plus, all optional, a Limelight "limelight", a goBILDA RGB
    // Indicator Light "rgb" (servo), the servos "flower1" / "flower2" and a REV Color Sensor V3 "color"
    // are the ONLY devices the code uses. Heading comes from the Pinpoint's own gyro: no hub "imu", no navX.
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
    /** ballin position at init and while the shooter is off (closed: the brake). Flipped by the team on 22 Dec, was 0.2 closed / 0 open. */
    public static double BALLIN_BRAKE = 0.0;
    /** ballin position while the shooter is on (open: pollen can go through). */
    public static double BALLIN_OPEN  = 0.23;
    /**
     * Closed it holds with power: without, the balls push it open (tried on the robot, 23 Dec). Open it gets there in
     * BALLIN_RELEASE_S (s), then no power: nothing pushes it shut. BALLIN_HOLD = false: no power when closed either.
     */
    public static boolean BALLIN_HOLD = true;
    public static double BALLIN_RELEASE_S = 0.6;
    // Flower servos: a mirrored pair, flower2 moves the other way (subsystems/Flowers).
    public static final String FLOWER_1 = "flower1", FLOWER_2 = "flower2";
    /** Up (both, at START), and where gamepad 2 left trigger + X moves them: both the same since the servo was fixed (team, 24 Dec). */
    public static double FLOWER_UP = 0.0, FLOWER_1_DOWN = 0.66, FLOWER_2_DOWN = 0.66;
    /** Up they are not held (team, 22 Dec): this long (s) to get there, then no power until X. */
    public static boolean FLOWER_HOLD_UP = false;
    public static double FLOWER_RELEASE_S = 1.0;
    /**
     * Auto (25 Dec): so long (s) the arms need to get down; before that the robot doesn't come near a flower. Not timed yet: the same
     * second as above. In TeleOp the drivers stood 0.6-1 s for it, about 22 in from the flower's middle (24-25 Dec logs).
     */
    public static double FLOWER_DOWN_S = 1.0;
    // REV Color Sensor V3 at the intake (22 Dec): sees which balls go in and out (subsystems/BallSensor).
    public static final String COLOR_SENSOR = "color";
    /** Rule G407: never more than 4 balls in the robot. */
    public static final int MAX_BALLS = 4;
    /** A ball in front of the sensor is nearer than this (in). "33541: Color Sensor Test" shows the distance. */
    public static double COLOR_BALL_IN = 3.0;
    /**
     * It has passed when the reflection drops to this part of its peak; the next one must rise this many times. Real log of
     * 23 Dec: one ball alone dips to 0.52-0.83 of its peak in the middle, balls touching each other to 0.15-0.27. (0.6 / 1.4
     * took such a dip for a second ball: 3 balls, 4 shown.) Checked again with the sensor turned (log of 13:50): 0.25-0.55 all
     * count right there.
     */
    public static double COLOR_GONE = 0.5, COLOR_RISE = 1.8;
    /** A ball standing in front of the sensor this long (s) is in; so long after it passed its color may still come. */
    public static double COLOR_STAY_S = 0.15, COLOR_LATE_S = 0.045;
    /**
     * Full, 4 of 4 (team, 23 Dec): a ball stands at the sensor while the intake pulls. Standing = its reflection stays within
     * COLOR_STEADY times for COLOR_FULL_S (s), or it is there for COLOR_FULL_ANY_S, however it wobbles. Gone for COLOR_EMPTY_S
     * with the intake pulling = it rolled on, not full. Real log of 22 Dec: the 4th stood within 1.05 times, a slow one that
     * went by changed 1.3 times in 0.4 s and was gone after 1.15 s.
     */
    public static double COLOR_STEADY = 1.2, COLOR_FULL_S = 0.4, COLOR_FULL_ANY_S = 1.5, COLOR_EMPTY_S = 0.3;
    /**
     * While the intake only holds the balls (INTAKE_HOLD_POWER) the 4th one stays in view. Out of view this long (s) = lost: 3 balls. Then a
     * reading only every COLOR_KEEP_PERIOD_S: at the full rate a loop took 24 ms instead of 4 (25 Dec logs), too slow for driving.
     */
    public static double COLOR_LOST_S = 0.6, COLOR_KEEP_PERIOD_S = 0.1;
    /** No reading for longer than this (s): the sensor was off (intake off, a burst), balls may have gone meanwhile. */
    public static double COLOR_PAUSE_S = 0.3;
    /** Darker than this (red + green + blue) says nothing about the color. */
    public static double COLOR_MIN_LIGHT = 60;
    /** Time between two readings (s). Only while the intake runs, on a thread of its own. */
    public static double COLOR_PERIOD_S = 0.008;

    // ---------------------------------------------------------------- motor directions
    // Flip these if a mechanism spins the wrong way.
    public static boolean REVERSE_INTAKE  = true;
    public static boolean REVERSE_SUPPLY  = false;
    public static boolean REVERSE_SHOOTER = true;
    /** Drive: goBILDA mecanum usually needs the left side reversed. Flip if a side drives backwards. */
    public static boolean REVERSE_LEFT_DRIVE  = true;
    public static boolean REVERSE_RIGHT_DRIVE = false;

    // ---------------------------------------------------------------- drive
    /** Computer Drive only: drive speed while gamepad 1's left bumper is held. (TeleOp's left bumper is reverse since 26 Dec 2026.) */
    public static double DRIVE_SLOW_SCALE = 0.35;
    /** Stick values smaller than this count as 0 (worn sticks don't creep the robot). */
    public static double STICK_DEADBAND   = 0.05;

    // ---------------------------------------------------------------- localization (20 Dec 2026)
    // CAD "Car (1).step": 2 x goBILDA 4-bar odometry pod 3110-0001-0002 (32 mm omni, 2000
    // counts/rev), one rolling forward and one rolling sideways. They plug into a goBILDA
    // Pinpoint odometry computer (X port = forward pod, Y port = sideways pod), the Pinpoint into
    // an I2C port (team, 20 Dec: "plugged into I2C"). A pod plugged straight into an I2C port
    // can't be read. Add the Pinpoint to the configuration as "goBILDA Pinpoint Odometry
    // Computer" (any name). Which way the pods count and where they sit is found by the
    // "33541 Odometry Setup" OpMode and saved in FIRST/settings/33541_odometry.txt
    // (tuning/OdometryStore). Until then: no position, no counter hit (field-centric and the
    // heading hold need only the Pinpoint's gyro and work anyway).
    // Each physical I2C port is its own bus: the configuration's bus must match the port used.
    /** Optional Limelight 3A, for the AprilTags under the hive cells. Missing from the configuration = odometry only. */
    public static final String LIMELIGHT_NAME = "limelight";
    /**
     * Its pipeline: AprilTags 36h11, tag size 82.55 mm, 3D on, Stream Orientation Normal, and the camera's place on the robot from the turning point on
     * the floor: LL Forward 0.096, Right 0, Up 0.212 m, Roll 180, Pitch 57, Yaw 0 (set and checked 23 Dec 2026). No field map needed.
     */
    public static int LIMELIGHT_PIPELINE = 0;
    /** goBILDA 4-bar pod: 2000 counts per rev of a 32 mm wheel (the Pinpoint's 19.894 ticks/mm). */
    public static double ODO_TICKS_PER_MM = 2000.0 / (32.0 * Math.PI);
    /** The Pinpoint's gyro scale. NaN: the one it has from goBILDA. "33541: Auto Calibrate" measures it against the field's wall. */
    public static double ODO_YAW_SCALAR = Double.NaN;
    /** +1 / -1 so that the X (forward) pod counts + going forward, the Y pod + going LEFT. Saved by the setup. */
    public static double ODO_FORWARD_SIGN = 1, ODO_SIDEWAYS_SIGN = 1;
    /**
     * Forward pod's distance to the LEFT of the turning centre (mm) and the sideways pod's
     * distance AHEAD of it (the Pinpoint's X and Y offsets). CAD: forward pod 53 mm to one side,
     * sideways pod 142.5 mm from the middle of the 4 wheels (front assumed = +y in the CAD).
     * The setup measures both. These defaults = SHOT_REF_* (the setup of 21 Dec); without any
     * saved setup there is no position, so they are never driven on.
     */
    public static double ODO_FORWARD_LEFT_MM = 28.2, ODO_SIDEWAYS_AHEAD_MM = 169.6;
    /**
     * The point of the robot that the shot tables and auto aim are worked out for, given by where the pods
     * are from it: the point the robot turned about in the 21 Dec setup. Another setup tracks a slightly
     * different point (wherever it turns about then); ShotLight converts, so a new setup doesn't move the
     * shots. (That setup said the sideways pod is BEHIND, counting backwards: it was made while the drive
     * motors' plugs had left / right the wrong way round. Right way round: ahead, counting forwards.)
     */
    public static final double SHOT_REF_FORWARD_LEFT_MM = 28.2, SHOT_REF_SIDEWAYS_AHEAD_MM = 169.6;
    /** Read the Pinpoint (a read takes ~10 ms, in its own thread: PinpointReader) this often; the pose is carried on in between. */
    public static double ODO_PERIOD_S = 0.02;
    /** Seconds of clear driving on an axis that decide which way its pod counts (old and rough setups). */
    public static double ODO_CHECK_S = 0.4;
    /**
     * The prediction the pods are weighed against (subsystems/PositionBlend): what the drive does with full power at
     * 12 V (in/s) before friction, how quickly it gets there (s), and the power that friction eats. Fitted to the real
     * drives of 22 Dec with the aluminium robot (11.35 kg); it follows a changed robot by itself, per run. false = pods alone.
     */
    public static boolean ODO_PREDICT = true;
    public static double ODO_PREDICT_FORWARD_IPS = 71, ODO_PREDICT_FORWARD_LAG_S = 0.305, ODO_PREDICT_FORWARD_FRICTION = 0.15;
    public static double ODO_PREDICT_LEFT_IPS = 66, ODO_PREDICT_LEFT_LAG_S = 0.255, ODO_PREDICT_LEFT_FRICTION = 0.07;
    /** The robot moves if the other pod or the gyro shake more than this (22 Dec logs: standing 0.00 and 0.002, moving 0.25 and 0.03 or more). */
    public static double ODO_SHAKE_IPS = 0.15, ODO_SHAKE_RADPS = 0.02;
    /**
     * The walls correct the position (subsystems/FieldWalls). The field, wall to wall (in), and how far the robot reaches from its
     * turning point to each side: MEASURE BOTH with a tape. The back stands on the wall at INIT; the others are from the CAD of
     * 22 Dec 23:23 (front: the intake's side plates with the flower arms up; with the arms down ROBOT_FRONT_ARMS_IN; sides: the
     * arms' plates). ROBOT_SIZE_UNSURE_IN: so much those three may be wrong, a smaller error at a wall is left alone. 0 once
     * they are measured.
     */
    public static boolean WALL_FIX = true;
    public static double FIELD_SIZE_IN = 141;
    public static double ROBOT_BACK_IN = 6.45, ROBOT_FRONT_IN = 8.5, ROBOT_LEFT_IN = 7.3, ROBOT_RIGHT_IN = 7.3;
    public static double ROBOT_FRONT_ARMS_IN = 13.5, ROBOT_SIZE_UNSURE_IN = 1;
    /** On their way down or up the flower arms reach further (CAD: 8 in from their axle to the tip). */
    public static double ROBOT_FRONT_SWING_IN = 15.0;
    /**
     * Turn rate = the Pinpoint gyro's own rate (same bulk read), not the heading change between
     * two reads with a 0.6 filter (~25 ms late): the heading hold controls it (TURN_KP).
     * Forward / sideways speeds are not the gyro's: they are what the pods counted since the last read. The Pinpoint's
     * own x / y speeds would save ~2 % in drivesim2d.py if they are as fresh as they should be; nobody says how noisy
     * they are, so the log has both (vx, vy and pp_vx, pp_vy). false = as before.
     */
    public static boolean ODO_GYRO_RATE = true;
    /** Limelight fix accepted only below this speed (in/s) and turn rate (rad/s): blur. */
    public static double LL_MAX_SPEED_IPS = 30, LL_MAX_TURN_RADPS = 1.0;
    /** While no OpMode runs the camera skips so many pictures after each one, so it stays cooler (subsystems/CameraRest). 0 = never rests. */
    public static int LL_REST_SKIP = 100;
    /**
     * THE HIVE'S TAGS (subsystems/HiveTags, FieldFix). Share of the difference to the odometry taken per picture (~48 a second): place, and
     * heading (3+ tags). The heading's is 1 / (LL_HEADING_FIRST + pictures so far) at the beginning: at INIT it becomes a long average.
     * One picture's place is good to 0.15 in, its heading isn't: standing still it wandered 10 deg within 15 s (23 Dec 2026).
     */
    public static double LL_GAIN = 0.10, LL_HEADING_GAIN = 0.0004, LL_HEADING_FIRST = 600;
    /** The first pictures must agree with each other. The place is the camera's; the start spot's heading is kept if it is within this (deg) of the camera's. */
    public static int LL_FIRST = 15;
    /** So many (~2 s) before the camera alone decides, against the start spot or the gyro's heading: a flipped tag stays flipped for a while. */
    public static int LL_ALONE = 100;
    public static double LL_START_IN = 5, LL_START_DEG = 12;
    /** Auto: the camera may move the start by this much (in, deg). More = wrong spot or wrong alliance: not used, the Driver Station says so. */
    public static double LL_AUTO_IN = 12, LL_AUTO_DEG = 15;
    /**
     * IS THE CAMERA SURE? If not, the picture doesn't count: the pods go on alone. It needs so many tags, that fit their pattern on the
     * hive this well (in; real pictures 0.18 to 0.43) and turned like the gyro says (deg; real ones wandered +-5), as high as they were when the
     * camera was set by the wall (in; else it moved in its mount, or the hive tips), the first pictures steady (in), and a place no further
     * than this outside the walls (in).
     */
    public static int LL_SURE_TAGS = 2;
    public static double LL_SURE_FIT_IN = 0.8, LL_SURE_DEG = 12, LL_SURE_HIGH_IN = 1.5, LL_SURE_STEADY_IN = 1.5, LL_SURE_OUTSIDE_IN = 6;
    /**
     * THE FLIP (HiveTags.leaveOut): a flat tag fits two poses, and the camera may take the wrong one. The tags are this well (in) on one line, or
     * one of them is wrong and left out; and this far (in) from what the others say, facing as the gyro says, it is left out too.
     */
    public static double LL_TAG_LINE_IN = 0.45, LL_TAG_OFF_IN = 1.5;
    /** Off by more than this (in): not believed, until so many pictures in a row say so. */
    public static double LL_JUMP_IN = 8;
    public static int LL_AGAIN = 25;
    /** Tags further than this (in) from the height they have with the cell up or down: neither. Nearer, LL_SURE_HIGH_IN decides if they count. */
    public static double LL_HEIGHT_IN = 5;
    /**
     * The camera's own error: it reads this much too far (in), and its tags this much too high (in). Measured 25 Dec 2026: 0.7 and 1.2 in at
     * two STARTs with the back on the wall, 1.0 with the arms at the wall behind a flower. Across the field the pods say 0 (9 runs, -1.1 to
     * +1.4; a wrong number here shows twice there). 23 and 24 Dec: 2.0 to 2.7 at three STARTs. Learned on at INIT with the back on the wall
     * (FieldFix; kept in FIRST/settings/), at most LL_TOO_FAR_IN.
     */
    public static double LL_READS_FAR_IN = 1.0, LL_READS_HIGH_IN = -1.0, LL_TOO_FAR_IN = 5;
    /**
     * One INIT at the wall reads up to 1 in too far or too near, so it counts only by this share, both ways, and all of them together move the
     * distance at most this much (in) from the measured one. Until 25 Dec a reading further away counted fully and a nearer one by a tenth: the
     * number only grew (3.5 in), and the robot thought it stood 3 in nearer to the hive than it did. The driver's word (GP2 left trigger + left stick down) counts fully.
     */
    public static double LL_LEARN_SHARE = 0.2, LL_LEARN_IN = 1.5;
    /** The camera has the robot this much (in) off the wall or more: then it doesn't stand at the wall, and nothing is learned from it. */
    public static double LL_AT_WALL_IN = 1.5;
    /** The walls correct the position again this long (s) after the last picture with tags. */
    public static double LL_WALLS_AFTER_S = 1;

    // ---------------------------------------------------------------- live field view (20 Dec 2026)
    /**
     * Live position page (field, robot, trail, counter-hit spot), served by the Control Hub's own
     * web server: join the robot's Wi-Fi with a laptop / phone, open http://192.168.43.1:8080/33541
     * (web/FieldViewWeb, page in TeamCode/src/main/assets/fieldview33541.html).
     * HOME / PRACTICE ONLY. At an event no laptop or phone may join the robot's Wi-Fi (R704.B, C)
     * and streaming other than the Driver Station app is banned (R704.D, BioBuzz manual): use the
     * Driver Station map there (TeleOp telemetry, bottom). The page sends only when it is asked,
     * so with nothing connected nothing is sent; false = the page and its data answer nothing.
     */
    public static boolean FIELD_VIEW_WEB = true;
    /** Driving from the page ("33541: Computer Drive", web/WebDrive): without a fresh command for this long (ms) the robot stops. */
    public static final int WEB_DRIVE_TIMEOUT_MS = 400;
    /** Driver Station map: trail of the last this many seconds. */
    public static double FIELD_MAP_TRAIL_S = 5.0;

    // ---------------------------------------------------------------- light (subsystems/StatusLight), shot zone (subsystems/ShotLight)
    /** goBILDA RGB Indicator Light (PWM), a servo in the configuration. Missing = no light. */
    public static final String SHOT_LIGHT_NAME = "rgb";
    /** false = the light stays off. */
    public static boolean SHOT_LIGHT_ON = true;
    /** Servo position per colour (goBILDA Product Insight #4: 1100 us red ... 1500 us green; below red = off). */
    // 0.280 gives 1104 us on a standard hub servo port, just above the 1100 us cutoff.
    public static double LIGHT_OFF = 0.0, LIGHT_RED = 0.280, LIGHT_ORANGE = 0.333, LIGHT_YELLOW = 0.388, LIGHT_GREEN = 0.500,
            LIGHT_BLUE = 0.611, LIGHT_VIOLET = 0.722, LIGHT_WHITE = 1.0;
    /**
     * The light turns green only when the camera and the math agree (team, 24 Dec 2026): the math says a burst scores from here, and the
     * camera was sure where the robot is within the last LL_AGREE_S (s), no more than LL_AGREE_IN (in) from there. Only the math: yellow.
     * Without a camera it never turns green then; false = the math alone decides.
     */
    public static boolean SHOT_LIGHT_NEEDS_CAMERA = true;
    public static double LL_AGREE_S = 2, LL_AGREE_IN = 4;
    /** Two colors in turn: each this long (s). White this long for every ball the color sensor counts in (s). */
    public static double LIGHT_BLINK_S = 0.25, LIGHT_COUNTED_S = 0.15;
    /**
     * The battery is nearly empty below this voltage at rest (BatteryWatch): the light flashes red and orange for LIGHT_BATTERY_S every
     * LIGHT_BATTERY_EVERY_S, and shows its usual color in between; not while the shooter is on. 12.2: in 30 runs of 23-25 Dec 2026 the
     * full batteries (12.4 V or more to the end) stay quiet, and the runs that ended below 12.1 V are told minutes before. It ends
     * BATTERY_LOW_BACK_V higher (V). BATTERY_QUIET_S: the motors are off this long first (s).
     */
    public static double BATTERY_LOW_V = 12.2, BATTERY_LOW_BACK_V = 0.15, BATTERY_QUIET_S = 0.8;
    public static double LIGHT_BATTERY_S = 1, LIGHT_BATTERY_EVERY_S = 4;
    /** After INIT, until START: through all the colors and back in this long (s). 0 = just yellow. */
    public static double LIGHT_BREATH_S = 6;
    /** Which way the shooter fires, degrees from the robot's front (0 = forward, 180 = backward). */
    public static double SHOOTER_FACING_DEG = 0;
    /**
     * SPEED BY DISTANCE (22 Dec 2026, team: "the robot should be able to shoot at any distance"): with a
     * position and a selected cell, every pollen's aim follows the distance and angle to it
     * (subsystems/DistanceSpeed). 0 change with the back against the wall, where the scoring window
     * was learned. Gamepad 2 left trigger + START toggles it; the Y speed never follows.
     */
    public static boolean SHOT_SPEED_BY_DISTANCE = true;
    /**
     * AUTO AIM (22 Dec 2026; by itself for the right trigger, else gamepad 2 left trigger + right bumper): the heading hold turns the robot to the hive cell
     * picked on gamepad 2 and keeps it there. How far the shooter's exit is RIGHT of the shot tables'
     * point (the robot aims that much further left): 0, the CAD has it on the middle line of the wheels.
     * If every aimed shot lands to one side: 1 in here = about 1 degree.
     */
    public static double AIM_EXIT_RIGHT_IN = 0;
    /** "AIMED" on the Driver Station: within this angle (deg). The simulated burst wants +-4. */
    public static double AIM_DONE_DEG = 2.5;
    /** SHOOTING WHILE DRIVING (subsystems/DrivingShot): aim and speed count on the pollen drifting along with the robot, from this speed on (in/s; all of it from twice that). 6 until 25 Dec 2026: with a burst asked for the robot drives only 5-7 in/s. */
    public static double SHOT_LEAD_FROM_IPS = 2;
    /** Auto aim while driving: how fast the aim beside the cell swings over is measured over this time (s), and counts up to this much (rad/s). */
    public static double SHOT_LEAD_RATE_S = 0.1, SHOT_LEAD_RATE_MAX = 3;
    /**
     * The burst while driving (control/WalkingShot): the supply starts once the robot is aimed within SHOT_WALK_DEG and at least
     * SHOT_WALK_IN of the pollen can go in (DrivingShot.in); with the left stick let go it waits at most SHOT_WALK_WAIT_S more. In
     * the burst a pollen on its way is held again when the robot is more than SHOT_WALK_ON_DEG off, or the flywheel
     * twice SHOT_WALK_OVER_RPM too fast (the driver turned round or stopped).
     */
    public static double SHOT_WALK_DEG = 6, SHOT_WALK_IN = 0.5, SHOT_WALK_WAIT_S = 0.6, SHOT_WALK_ON_DEG = 9, SHOT_WALK_OVER_RPM = 40;
    /**
     * The one button (right trigger) turns the robot to the hive while the flywheel spins up. Standing, the supply starts once it is within this
     * angle (deg), and this long after the press at the latest (s): a wrong position, or something in the way, must not stop the burst.
     */
    public static double SHOT_AIM_DEG = 4, SHOT_AIM_WAIT_S = 1.2;
    /**
     * While a burst is wanted and pollen are left, the left stick drives at most this fast (in/s; 0 = no
     * limit): MAX from BURST_STRONG_V up, WEAK up to BURST_WEAK_V (battery at rest). Team, 25 Dec 2026: "restrict the moving speed
     * while opening shooter". In those logs the robot drove 28-65 in/s in the bursts and the right speed changed faster than the
     * flywheel can follow. Simulated, trigger and stick together, all 4 in / burst: 13.2 V no limit 73 % 1.32 s, 26 in/s 88 % 1.09 s,
     * 16 in/s 96 % 1.01 s, 12 in/s 97 % 0.98 s; 12.0 V 66 % 1.46 s, 76 % 1.33 s, 84 % 1.28 s, 89 % 1.26 s; 8 in/s is worse again.
     */
    public static double SHOT_WALK_MAX_IPS = 16, SHOT_WALK_MAX_WEAK_IPS = 12;
    /**
     * Red when the speed needed here is this much above what the battery gives (rpm): fewer than 2 of 4 go in then (simulator, at the wall:
     * 11.4 V at rest), the same limit as the edge of the green area.
     */
    public static double SHOT_LIGHT_SHORT_RPM = 120;
    /**
     * What the battery gives, for the light only: its voltage without jumps (SMOOTH), the best of the last DIP to 2 x DIP seconds. Every
     * start of a motor pulls it down for a moment, every braking one pushes it up: on 24 Dec 2026 the light flickered red in bursts and while
     * driving. In those logs this is within ~0.3 V of the battery at rest. HOLD_V = what the turning flywheel costs, while it is off.
     */
    public static double SHOT_LIGHT_SMOOTH_S = 0.3, SHOT_LIGHT_DIP_S = 5, SHOT_LIGHT_HOLD_V = 0.2;
    /** Separate aim cue within this angle of the hive (deg). Simulated at the best spot, 4400 rpm: 3.1 of 4
     *  in when aimed, 2.6-2.8 at 6 deg off, 2.1-2.4 at 10 (was 10). */
    public static double SHOT_LIGHT_ANGLE_DEG = 6;

    // ---------------------------------------------------------------- field-centric drive + holds
    /** Gamepad 1 left stick moves the robot on the FIELD (away from the driver = forward). */
    public static boolean FIELD_CENTRIC = true;
    // Gains of the holds: tools/physim/drivesim2d.py (2-D mecanum + Pinpoint + DriveAssist),
    // searched over 5 robots (11-18 kg, grip 0.8-1.2, loop 6-16 ms), checked on 6 more (9-20 kg,
    // grip 0.6-1.3, loop 5-25 ms, noisy sensors) and with every gain x1.5. 20 Dec, standing hits
    // from the front, back, sides, corners, rams, shoves (worst of the 11 robots), before -> now:
    // swings 3-7 -> 1-2; past its spot up to 2.1 -> 1.0 in; heading past up to 13.8 -> 1.4 deg; a
    // let-go full-speed turn swings back up to 17 -> 0.5 deg. Cost: back on its spot 0.1-0.2 s
    // later (14 kg, front hit: 0.72 -> 0.81 s); stiffer position gains brought the swings back.
    // 21 Dec: the heading hold retuned for the robot's real loop (hub log: ~12 ms loops, +6 ms on
    // the loops that read the Pinpoint, every ~30 ms). Standing still, KD 0.36 swung the heading
    // +-1.5-3 deg ~6.5 times a second (the damping acts on a turn rate ~30 ms old and overshoots).
    // Sim, 6 builds on that loop: still wobble 15 -> 0.55 deg p-p; back within 2 deg after a hit
    // 1.56 -> 0.54 s avg. On the 11 sim robots: 0.66 -> 0.59 s; the heaviest swing back up to
    // 5.5 deg past after a hard hit (was 1.4). KD 0.30 already wobbles on the lightest-turning build.
    /** Right stick released: hold the heading (Pinpoint gyro). */
    public static boolean HEADING_HOLD = true;
    /** Only the Odometry Setup still steers with these: turn power per radian of heading error, and per rad/s of turn rate. */
    public static double HEADING_KP = 2.2, HEADING_KD = 0.24;
    /** Turn power added to start a small correction (wheels stick below ~0.05), and the
     *  heading error (rad) below which the hold only damps (0.09 deg). */
    public static double HEADING_KS = 0.017, HEADING_DEADBAND_RAD = 0.0016;
    /**
     * Heading hold and auto aim (control/TurnLoop): they control the turning SPEED the Pinpoint's gyro reports (team idea,
     * 22 Dec). Wanted speed = TURN_PER_RAD (rad/s per rad off), but slow enough to stop in time with TURN_BRAKE (rad/s2),
     * at most TURN_MAX (rad/s). TURN_KP = turn power per rad/s too slow. TURN_KI = how fast the push grows (power per
     * second and rad/s) while friction holds it, at most TURN_PUSH_MAX, only while slower than TURN_PUSH_BELOW (rad/s).
     * Simulated on robots matched to the 21-22 Dec logs, before (KP 2.2 / KD 0.24 on the heading) -> now: on target
     * after 0.70 -> 0.52 s, with a hub loop as slow as 37 ms it swings 2.4 deg instead of 16.
     * TURN_KP was 0.18 until 23 Dec: on a fresh battery (13.8 V) the robot swung +-1-2 deg, 5 times a second (log of 14:03, 20 of 96
     * standing seconds). It answers turn power ~3 x faster than the simulated ones it was tuned on, ~30 ms late. On simulated robots
     * that do the same (drivesim2d.py, QUICK) 0.10 doesn't swing and aims faster standing. 0.12-0.14 are enough too, with less margin.
     * It still wobbles fast on the real robot? TURN_PER_RAD (7).
     */
    public static double TURN_PER_RAD = 8.5, TURN_BRAKE = 9, TURN_MAX = 7, TURN_KP = 0.10;
    public static double TURN_KI = 1.0, TURN_PUSH_MAX = 0.15, TURN_PUSH_BELOW = 0.6;
    /**
     * Standing this close (deg) and turning slower than TURN_REST_RATE (rad/s) the turn motors rest, until it is TURN_WAKE_DEG
     * off or turns faster than TURN_WAKE_RATE (a hit). TURN_REST_DEG = 0: never. The slow wobble of 23 Dec: it pushed 32-75 % of the
     * standing time against friction and jerked every 1.4-2.6 s. Simulated on 24 robots that jerk like ours (drivesim2d.py,
     * T_REST): 2-3 jerks in 8 s -> 0, as close to its heading as before (0.4 deg), aims and undoes hits as fast. 0.5 / 1.0 still
     * jerked on one of them.
     */
    public static double TURN_REST_DEG = 0.7, TURN_WAKE_DEG = 1.2, TURN_REST_RATE = 0.05, TURN_WAKE_RATE = 0.25;
    /**
     * Full speed sideways (DriveAssist, Drivetrain, 23 Dec 2026). In the full-stick strafes of 22 Dec only 75 % of the motors' power went
     * sideways: 14 % went into the other axis (stick or heading a few degrees off), 11 % into turning back.
     * DRIVE_STRAIGHT_DEG: at full stick, this close to straight or sideways (of the robot) = exactly that way. 0 = off.
     * DRIVE_YAW_FF: turn power per sideways power, against the turn it causes: driving right turns our robot clockwise, left
     * counterclockwise (80 % of 99 strafes). Most likely the left back wheel (LB) pushes 12-20 % less than the others
     * (README "Full speed sideways"). Once it strafes straight by itself: 0 here, and ~9 % faster sideways.
     * Tuned with drivesim2d.py strafe: 4 % further in 1.2 s, 5 % in 2 s.
     */
    public static double DRIVE_STRAIGHT_DEG = 8, DRIVE_YAW_FF = 0.07;
    /**
     * Nose first (control/NoseFirst, TeleOp, 26 Dec 2026): a mecanum robot is fastest along its own nose (43 real logs: 72 in/s forward or
     * back, 55 at 45 deg). The left stick at NOSE_STICK or more for NOSE_AFTER_S turns the nearest end, front or back, the way it drives,
     * with at most NOSE_RATE rad/s, when that is NOSE_FROM_DEG to NOSE_TO_DEG away; NOSE_DONE_DEG = there. Nearly sideways is left alone.
     * NOSE_FIRST: on at INIT; gamepad 2 left trigger + left bumper switches it.
     * Simulated (drivesim2d.py nose, a robot as fast as ours), 18-60 deg off: 96 in 1.98 -> 1.84 s, 48 in 1.15 -> 1.14, shorter ones the same.
     * NOSE_AFTER_S: half of our real full-stick drives at an angle end within 11 in. Turning at once would win more on the
     * long ones, but turn the robot ~30 deg on every short hop for nothing.
     */
    public static boolean NOSE_FIRST = true;
    public static double NOSE_STICK = 0.9, NOSE_AFTER_S = 0.45, NOSE_FROM_DEG = 12, NOSE_TO_DEG = 65, NOSE_DONE_DEG = 3, NOSE_RATE = 2;
    /**
     * Help for the driver next to things (control/DriverHelp, TeleOp, 26 Dec 2026). It never drives by itself.
     * DRIVER_HELP: on at INIT; gamepad 2 left trigger + left bumper held 0.5 s switches it.
     * HELP_WALLS, soft walls: into a wall, the hives' frame or a flower only so fast that braking with HELP_BRAKE_IPS2 (in/s2) leaves HELP_TOUCH_IPS (in/s) when it
     * touches. It begins HELP_EARLY_IN early (3 of 4 real bangs came at most 2 in before the position said so) and counts HELP_DELAY_S ahead (loop, Pinpoint,
     * motors). HELP_GAIN: power per in/s too fast. HELP_THROUGH_IN: so much further than the wall lets it = the position is wrong, no help there.
     */
    public static boolean DRIVER_HELP = true, HELP_WALLS = true, HELP_LEGS = true, HELP_SQUARE = true;
    public static double HELP_TOUCH_IPS = 15, HELP_BRAKE_IPS2 = 140, HELP_EARLY_IN = 2, HELP_DELAY_S = 0.05, HELP_GAIN = 0.03, HELP_THROUGH_IN = 5;
    /**
     * HELP_LEGS, leg help: from HELP_LEG_STICK on, what the robot would catch within HELP_LEG_S (and HELP_LEG_AHEAD_IN more) by at most HELP_LEG_IN (the end of
     * the hives' frame: always) or HELP_FLOWER_IN (a flower: straight at it is meant) bends its way by at most HELP_LEG_DEG, to go past with
     * HELP_LEG_CLEAR_IN of room. It begins only once the way must bend by HELP_LEG_FROM_DEG: until then the driver may still steer clear (in the logs
     * they mostly do). HELP_LEG_ROLL_S: so long it rolls on sideways after that.
     */
    public static double HELP_LEG_IN = 11, HELP_FLOWER_IN = 5, HELP_LEG_ROLL_S = 0.2, HELP_LEG_AHEAD_IN = 5, HELP_LEG_S = 0.35, HELP_LEG_FROM_DEG = 25, HELP_LEG_DEG = 35, HELP_LEG_CLEAR_IN = 1.5, HELP_LEG_STICK = 0.5;
    /**
     * HELP_SQUARE, wall help: loading, HELP_SQUARE_IN from a wall or there in HELP_SQUARE_S, at most HELP_SQUARE_DEG off = it turns flat to it.
     * After the right stick only when that left it within HELP_HAND_DEG.
     */
    public static double HELP_SQUARE_IN = 10, HELP_SQUARE_S = 0.25, HELP_SQUARE_DEG = 30, HELP_HAND_DEG = 12;
    /**
     * While the left stick drives, the wheels with power left do the turning (Drivetrain.mix). At 45 deg to the nose two wheels do
     * all the driving and two almost nothing, so a turn needn't take power from the drive. Not while aiming: at full stick it went
     * further past the hive (simulated: 14.8 instead of 7.8 deg at worst). false: all 4 share it alike, as before.
     */
    public static boolean DRIVE_IDLE_TURN = true;
    /**
     * Right stick released while the robot still turns: brake the turn first (turn power per
     * rad/s), and lock the heading only once it turns slower than HEADING_LOCK_RATE (rad/s), or
     * after HEADING_LOCK_MAX_S. (Before: locked after 0.25 s wherever it was, and a heavy robot
     * still coasting then swung back 2-11 deg - simulated, tools/physim/drivesim2d.py.)
     */
    public static double HEADING_BRAKE_KD = 0.16, HEADING_LOCK_RATE = 0.47, HEADING_LOCK_MAX_S = 1.0;
    /** Counter hit: sticks released and the robot stopped -> lock the spot (and heading) and come back to it if hit from any side. */
    public static boolean POSITION_HOLD = true;
    /** Drive power per inch of position error, per in/s of speed (damping), and to start moving. 22 Dec: tuned again on
     *  simulated robots that drive like ours in the logs (they drove 1.4 x too far before), with the speed of the
     *  last read alone instead of a 0.6 filter (~17 ms fresher): 0.215 / 0.035 -> 0.26 / 0.036. 23 Dec: 0.25 / 0.042 with
     *  a robot that turns when it strafes, like ours (less swinging back over the spot, 15 % better over all hits; auto aim as fast as before). */
    public static double HOLD_KP_PER_IN = 0.25, HOLD_KD_PER_IPS = 0.042, HOLD_KS = 0.05;
    /** Closer than this (in) counts as "in place": no power (no buzzing; 0.17 with KS 0.084 buzzed 0.8 in
     *  in the sim on a robot reacting 50 % harder than modelled). */
    public static double HOLD_DEADBAND_IN = 0.25;
    /**
     * The counter hit measures its way back with what the pods counted since the spot was set (PodCount). The
     * position on the field gets this share of it (0 = pods only), as long as it is possible: no leap, inside the
     * field, and not further than HOLD_FIELD_APART_IN (in) from what the pods counted (control/HoldSpot, team 22 Dec).
     */
    public static double HOLD_FIELD_WEIGHT = 0.3, HOLD_FIELD_APART_IN = 4;
    /** Lock the spot once the robot is slower than this (in/s) after the sticks are released. */
    public static double HOLD_ENGAGE_SPEED_IPS = 2.0;
    /**
     * Most drive power the position hold may use. While a burst is shooting it is held to 0.3:
     * simulated bump (100 N for 0.1 s, 14 kg robot): back in 244 ms at 1.0 but the flywheel
     * loses 76 rpm; at 0.3 back in 348 ms and the flywheel loses 11 rpm (tools/physim/drivesim.py).
     * The heading hold is never limited (aim matters most, and turning in place draws little).
     */
    public static double HOLD_MAX_POWER = 1.0, HOLD_MAX_POWER_SHOOTING = 0.3;
    /**
     * Standing, hit off-centre (it also turns the robot): the heading hold gets the drive power
     * first, the position hold what is left but at least this share; then the drivetrain shares
     * it out. 0 = heading strictly first, 1 = shared out equally (before 20 Dec). Simulated, 14 kg
     * robot hit on a front corner (150 N, 0.15 s): 1 -> turned 58 deg, pushed 11.9 in, back on
     * its spot in 1.27 s; 0.5 -> 43 deg, 15.0 in, 1.34 s; 0 -> 32 deg, 17.2 in, 1.39 s. The worst
     * of 11 simulated robots (a light one) was turned 167 / 127 / 109 deg by the same hit.
     */
    public static double HOLD_MIN_SHARE = 0.5;
    /**
     * Pin guard (rule G421: no PINNING an opponent - keeping it from moving by contact, also
     * against a wall or a field element - for more than 3 s; a MAJOR FOUL, and another every 3 s).
     * The counter hit drives back to its spot. If a robot stands in the way, braced on a wall, ours
     * would press on it for as long as it stays: OUR pin. When others push or pin ours, it must fight.
     * So when the hold has pushed (at least PIN_PUSH of its max power, PIN_MIN_IN or more off its
     * spot) for PIN_STALL_S without getting back (slower than PIN_STILL_IPS towards or away from
     * the spot), it checks who is pushing whom:
     *  1) push nothing for PIN_EASE_S. Pushed away PIN_PUSHED_IN -> a robot pushes OURS: fight on.
     *  2) back off gently (PIN_BACK_POWER, away from the spot) for up to PIN_BACK_S. Gets away
     *     (PIN_FREE_IN, still backing at PIN_FREE_IPS or faster, turning slower than PIN_FREE_TURN
     *     rad/s: a robot squaring up on a wall creeps back into the room that makes) -> it was
     *     pressing on something that doesn't push: let go, the spot is here now. Can't -> something
     *     pins OURS on a wall: fight on.
     * After "fight on" it checks again only after PIN_REPROBE_S.
     * 22 Dec: PIN_MIN_IN 0.75 -> 0.35 in. A robot that stopped 0.3-0.75 in from our spot was pressed on with ~0.2 power
     * and never let go: 33 of 225 simulated cases touched it for more than 3 s, now 4 (just outside the 0.25 in where
     * the hold is off).
     * Simulated (tools/physim/drivesim2d.py, 11 robots; another robot shoved ours and then stays,
     * braced; front, left, front corner, back-left, after a short hit): let go 55 of 55, 1.1-2.5 s
     * after the contact began, pressing on it at most 1.1 s (3 s is the rule). Others pinning ours
     * on a wall behind / at the side, 120 and 200 N for 4 s, off-centre too: let go 0 of 55. Pushed
     * 4 s in the open (70 / 100 / 140 N): let go 0 of 33. No check started in any ordinary hit,
     * turn or stop (396 runs, also with every gain x1.5). Cost: each check stops resisting for
     * 0.25-0.55 s (every 2-2.6 s while a robot keeps pushing ours): 70 N for 4 s pushed the
     * stiffest robot 3.2 in instead of 2.5.
     */
    public static boolean PIN_GUARD = true;
    public static double PIN_MIN_IN = 0.35, PIN_PUSH = 0.15, PIN_STILL_IPS = 1.5, PIN_STALL_S = 0.6;
    public static double PIN_EASE_S = 0.25, PIN_PUSHED_IN = 0.3;
    public static double PIN_BACK_S = 0.3, PIN_BACK_POWER = 0.25, PIN_FREE_IN = 0.4, PIN_FREE_IPS = 4.0, PIN_FREE_TURN = 0.15;
    public static double PIN_REPROBE_S = 2.0;

    // ---------------------------------------------------------------- drive motors + battery
    // CAD: 4 x goBILDA 5203-2402-0014 (435 rpm, 13.7:1) on 104 mm mecanum 3625-0202-0104.
    // Datasheet at 12 V: stall 9.2 A, free 0.25 A -> 1.30 ohm.
    public static double DRIVE_FREE_RPM = 435;
    public static double DRIVE_WHEEL_RADIUS_MM = 52;
    /** Half wheelbase + half track (mm): the wheel speed of a turn = this x turn rate. CAD: 107.5 + ~145. */
    public static double DRIVE_TURN_ARM_MM = 252;
    public static double DRIVE_MOTOR_OHMS = 12.0 / 9.2;
    /**
     * Reversal cap: while a drive motor BRAKES its wheel (stick reversed), keep its current at or
     * below DRIVE_BRAKE_CAP_V / DRIVE_MOTOR_OHMS (12 V = 9.2 A, its 12 V stall current). It never
     * touches a motor that is speeding its wheel up.
     * Why it is not slower: 4 motors at 9.2 A push 141 N; mecanum on tiles slips above
     * mu * m * g / sqrt(2) (97 N for 14 kg at mu 1), so braking is already as hard as the
     * tiles allow. Without the cap, full reverse at full speed drives (V + back-EMF) / 1.3 ohm
     * through each motor - up to 2x stall - and the battery (0.166 ohm, see BATTERY_OHMS) drops
     * to ~5 V. Simulated (drivesim.py): lowest battery 5.2 V -> 8.6 V; stop 378 ms -> 378 ms;
     * full speed backwards 1068 ms -> 1066 ms (11-18 kg, mu 0.8-1.2: never slower).
     */
    public static boolean DRIVE_REVERSAL_CAP = true;
    public static double DRIVE_BRAKE_CAP_V = 12.0;
    /**
     * A wheel that starts (power above DRIVE_START_FROM) gets at most DRIVE_START_V volts, rising to full power within
     * DRIVE_START_S seconds: more only spins it on the tiles. Simulated on our robot (drivesim2d.py): the same distance after
     * 0.3, 0.6 and 1.2 s, the battery's lowest 9.7 instead of 8.6 V. DRIVE_START_S = 0: off.
     */
    public static double DRIVE_START_V = 8, DRIVE_START_S = 0.10, DRIVE_START_FROM = 0.3;
    /**
     * Battery + switch + fuse + wiring resistance (ohm). Fitted on the 19 Dec logs: 2481 volt
     * readings vs the shooter's current: 12.58 V at 0-1 A, 11.99 V at 3-4 A, 11.09 V at 8-9 A.
     * (A healthy battery and wiring is ~0.08 ohm: this one loses 1.7 V per 10 A.)
     */
    public static double BATTERY_OHMS = 0.166;
    /**
     * Read the battery every this many seconds while the shooter is on / otherwise. A read costs the loop ~3-4 ms. 0.05
     * since 23 Dec 2026, before: 0.02 (simulated: the same 4 of 4 up to 0.12).
     */
    public static double VOLT_PERIOD_SHOOTING_S = 0.05, VOLT_PERIOD_S = 0.25;
    /** Drive and supply motors: a smaller change of power than this is not sent (each command ~0.7 ms of the loop). */
    public static double MOTOR_STEP = 0.01;
    /**
     * Between readings, move the last reading by BATTERY_OHMS x the change in the current the
     * robot can see (drive from odometry + flywheel): the shooter sees a drive-caused sag in the
     * same loop instead of up to 0.25 s later.
     */
    public static boolean VOLT_PREDICT = true;

    // ---------------------------------------------------------------- intake / supply
    public static double INTAKE_POWER  = 1.0;
    public static double OUTTAKE_POWER = -0.8;
    /**
     * A burst (team, 23 Dec): the intake runs along with the supply for this long (s of supply running; 0 = off), to push the
     * last pollen from between intake and supply into the line. In a burst's short pulses the supply moves a pollen's
     * length in ~0.1 s, and the intake has the same motor: ~2 lengths at this power. At full power it cost the flywheel its
     * battery: simulated at 11.7 V 78% instead of 85% of the bursts 4 of 4.
     */
    public static double INTAKE_PUSH_S = 0.35, INTAKE_PUSH_POWER = 0.7;
    /** ... and again, at full power, when the supply runs this long (s) without a hit: the last one still hangs. Real bursts need up to 0.24. */
    public static double INTAKE_PUSH_AGAIN_S = 0.25;
    /**
     * KEEP THE LAST POLLEN IN (team, 25 Dec 2026: "add a little spin to intake to keep it in"; control/IntakeHold): the 4th one rolled out of the
     * stopped intake when the robot drove off. With balls in and the shooter off the intake turns at INTAKE_HOLD_POWER (0 = off) while one can
     * roll out: the robot brakes or backs up (its drive power asks for INTAKE_HOLD_IPS (in/s) less than it drives forward, or it drives back that fast), turns faster than
     * INTAKE_HOLD_TURN (rad/s) or drives sideways faster than INTAKE_HOLD_SIDE_IPS, and INTAKE_HOLD_S longer. Not straight ahead: that keeps
     * them in anyway, and there it could pull in a 5th ball (G407). Only a slow roll (team: "do not take away the chassis voltage"): 0.3-0.6 A,
     * 0.04-0.1 V of the battery, by the motor model. Slower may not turn: the supply's friction, the same motor, eats 0.16-0.35 (25 Dec logs).
     * Not tried on the robot yet.
     */
    public static double INTAKE_HOLD_POWER = 0.25, INTAKE_HOLD_IPS = 12, INTAKE_HOLD_TURN = 2.5, INTAKE_HOLD_SIDE_IPS = 20, INTAKE_HOLD_S = 0.5;
    /** Supply power while feeding (1 = full). No battery slow-down, no stops, no slow feed. */
    public static double SUPPLY_FEED_POWER = 1.0;
    public static double SUPPLY_REVERSE_POWER = -0.6;
    /** At full power and not turning for this long (s): the light says it is stuck. */
    public static double SUPPLY_STUCK_S = 0.4;
    /**
     * INTAKING (left trigger, shooter OFF) the supply runs slower, at this speed, held by a PID (22 Dec
     * 2026, team request). A pollen that brakes it gets more power, up to full. Shooting never uses this:
     * a burst feeds at SUPPLY_FEED_POWER as before. 0 = off (full power while intaking too).
     * Half of the motor's 1620 rpm. Lower = the wheels grip slower, but loading takes longer.
     */
    public static double SUPPLY_INTAKE_RPM = 800;
    /** Supply (and intake) motor: goBILDA 5203, 1620 rpm at 12 V (team, 22 Dec; the CAD still shows 1150). */
    public static double SUPPLY_FREE_RPM = 1620, SUPPLY_TICKS_PER_REV = 103.8;
    /**
     * Power per rpm missing, per rpm x s, per rpm/s. Swept on a motor model (24 robots: 0.05-0.3 s to speed
     * up, 10.5-13 V, 12-20 ms loops): from KP 0.001 up the supply can swing, because the hub's speed is ~50 ms
     * old; D made it worse, so it is 0.
     */
    public static double SUPPLY_KP = 0.0007, SUPPLY_KI = 0.002, SUPPLY_KD = 0;
    /**
     * The PID runs this often (s), not every loop: its speed is the only thing read from the Expansion Hub, and that waits in the same
     * queue as every motor command. Simulated (26 Dec 2026): it holds its speed the same from 13 to 50 ms, and a loop while loading is
     * estimated at ~20 instead of 24 ms driving, 7 instead of 13 standing (logs of 25-26 Dec: 25 and 13).
     */
    public static double SUPPLY_PERIOD_S = 0.03;

    // ---------------------------------------------------------------- shooter
    /** Encoder ticks per output revolution. goBILDA 6000rpm (1:1) = 28. */
    public static double SHOOTER_TICKS_PER_REV = 28.0;
    /** Flywheel:motor speed ratio. CAD: 10T sprocket -> 10T sprocket = 1.0. */
    public static double SHOOTER_GEAR_RATIO = 1.0;

    /** Shooting speeds: gamepad 2 left trigger + A and Y (saved; the A speed is what the team shoots with). */
    public static double SHOOTER_NEAR_RPM = 5000;
    public static double SHOOTER_FAR_RPM  = 4200;
    public static double SHOOTER_MAX_RPM  = 6000;
    public static double SHOOTER_RPM_STEP = 50;

    /**
     * A burst asked for: wait this long (s), then the supply feeds.
     * Only with MODEL_CONTROL off: otherwise the burst waits until the flywheel holds pollen 1's
     * start speed instead.
     */
    public static double BURST_SPINUP_DELAY = 0.5;
    /**
     * The shooter on one button (OneButtonShot): the supply ran this long (s) without another ball = the robot is empty. 1518 real balls of
     * 24 and 25 Dec: the next one came within 0.41 s of it (99 %), two took longer than 0.7 s. SHOT_NOTHING_S: no ball at all yet (the
     * first took 1.4 s twice), or the 4th's count is not sure yet.
     */
    public static double SHOT_EMPTY_S = 0.7, SHOT_NOTHING_S = 1.5;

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
    //    cross-bar (now 0.4mm). If the moving front stack (~4 m/s at 12 V with the 1620 rpm motor) added to the shot, the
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
     * 2-4). On at every start; gamepad 2 both triggers together toggle it. false = plain PIDF with the saved gains.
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
     * 0 = off. 50 since 24 Dec 2026, before: 180, a first guess: most of what flew too high then was the flywheel shooting over its
     * aim (SHOOTER_SEE_NOW). What is left is the push itself, 34-52 rpm per volt (SHOOTER-MATH-33541.md).
     */
    public static double BATTERY_START_RPM_PER_V = 50;
    public static double BATTERY_START_REF_V     = 13.2;
    /**
     * The battery for that: what it gives while the flywheel just holds its speed, calmed over this many seconds when it sags and
     * recovers. Until 24 Dec 2026 it followed the battery within 0.05 s: every push of the flywheel itself (0.4 V) moved the aim by
     * 70 rpm, and the aim moved the power again.
     */
    public static double BATTERY_SAG_S = 3, BATTERY_BACK_S = 0.5;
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
     * pollen's aim (within POLLEN_TOL_RPM) when it touches the roller; then the supply runs until that
     * pollen must have touched (POLLEN_STOP_MARGIN_S). When the flywheel is already there the supply does
     * not stop at all.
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
    /**
     * A held pollen is let go when the flywheel will be at most this far below its aim on arrival. Its aim is the LOWEST speed
     * worth waiting for: up to the highest that scores as well (ShotWindow.Plan.most, at least POLLEN_OVER_RPM above) is fine too.
     * 0 since 24 Dec 2026: simulated at 12.0-12.4 V ~5 % more bursts with all 4 in than with 8, for 0.01-0.03 s. 23 Dec: 8; before: 60.
     */
    public static double POLLEN_TOL_RPM = 0;
    public static double POLLEN_OVER_RPM = 60;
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
     * "dec25" since 25 Dec 2026: the same reports with their speeds corrected (ShotWindow.START_REPORTS), then the team's new
     * ones. The dec19b file stays on the hub; "dec19b" here goes back to it.
     * "dec25b" since 25 Dec 2026, 10:00: the same and the reports of 25 Dec with the right distances (ShotWindow.START_REPORTS,
     * DistanceSpeed.START_REPORTS): the camera error the robot had learned was 2.5 in off.
     */
    public static String SHOT_WINDOW_BUILD = "dec25b";
    /**
     * The share of the best chance that all 4 go in which a burst may give up to be faster (ShotWindow.planPerPollen; team,
     * 25 Dec 2026: "while keeping fastest shooting ... get 4/4 and 95+%"). 0 = only the chance counts. Simulated from 13 V up:
     * 0.02 is 0.02-0.06 s faster per burst than 0.005 and as many go in. 0.05 is faster still, but once the robot has learned from reports
     * it costs hits (13.0 V: 92-96 -> 86 % all 4 in). At 12.4 V every bit costs hits, so there it is BURST_GIVE_UP_WEAK: up to BURST_WEAK_V
     * (battery at rest); from BURST_STRONG_V up it is BURST_GIVE_UP.
     */
    public static double BURST_GIVE_UP = 0.02, BURST_GIVE_UP_WEAK = 0.005;
    public static double BURST_WEAK_V = 12.4, BURST_STRONG_V = 12.8;
    /** One pollen takes this much speed (rpm) within this time (s) of its touch. */
    public static double POLLEN_TAKES_RPM = 330, POLLEN_CONTACT_S = 0.05;
    /**
     * THE SCORING WINDOW'S SHAPE (ShotWindow): this share of the pollen lands anywhere, whatever its speed, so a few bad ones
     * at a good speed don't make the window look narrow; and the hive's own shape says how wide it is
     * (SimShotDatabase.WALL_WINDOW_RPM), sure to about SHOT_WIDTH_SURE_RPM.
     */
    public static double SHOT_STRAY = 0.15, SHOT_WIDTH_SURE_RPM = 50;
    /** A pollen up to this much (rpm) too fast hits the cell's top edge, and this share of those falls down in front of it: reported LOW. */
    public static double SHOT_FALLS_BACK = 0.5, SHOT_FALLS_BACK_RPM = 225;
    /**
     * THE SHOT CHANGED (a new grip layer, tightened screws): when a reported burst fits a window that moved by about CHANGE_RPM
     * better than the learned one, the older reports count less, by up to FADES. CHANGE_CHANCE: how likely that is before
     * looking at the burst. Otherwise all reports count alike, however old. It was 0.2 until 25 Dec: then every few bursts look like a change by
     * chance alone, a few reports decide, and the aim at START was 20 to 60 rpm higher. The 39 bursts of 25 Dec, each foretold from those before:
     * 0.05 foretells best (0.7 better in ln than 0.2; little, so look again with more reports).
     */
    public static double CHANGE_RPM = 120, CHANGE_CHANCE = 0.05, FADES = 0.8;
    /**
     * AUTO ADJUST (tuning/AutoAdjust, 23 Dec 2026): the shooter measures while it shoots how much speed a pollen really takes
     * and how hard the motor really pushes, and counts and times the pollen with that instead of the fixed numbers.
     * false = the fixed numbers, as before.
     */
    public static boolean AUTO_ADJUST = true;
    /** What a pollen takes: each one seen alone moves the number by this share of the difference; its limits (rpm). */
    public static double ADJUST_TAKES_SHARE = 0.4, ADJUST_TAKES_MIN = 330, ADJUST_TAKES_MAX = 600;
    /** More than this many times the usual: maybe two pollen, not counted. */
    public static double ADJUST_TWO_POLLEN = 1.65;
    /** The motor's push: corrected by this share with every ADJUST_PUSH_RPM of push, above ADJUST_FROM_RPM; its limits. */
    public static double ADJUST_STRENGTH_SHARE = 0.35, ADJUST_PUSH_RPM = 3000, ADJUST_FROM_RPM = 2500;
    public static double ADJUST_STRENGTH_MIN = 0.80, ADJUST_STRENGTH_MAX = 1.08;
    /** Below this share of the calibrated push the Driver Station says so. */
    public static double ADJUST_WEAK = 0.93;
    /** Pollen 2-4 more than ADJUST_SHORT_RPM below the aim: wait for UP more; otherwise DOWN less; at most MAX (rpm). */
    public static double ADJUST_SHORT_RPM = 60, ADJUST_UP_RPM = 30, ADJUST_DOWN_RPM = 6, ADJUST_EXTRA_MAX = 120;
    /**
     * ... and the other way: they left 22 rpm ABOVE the aim (median of 548 pollen, 24 and 25 Dec 2026, the same at every battery, however long
     * they waited): the flywheel gains a little longer than counted until they touch. The simulated shooter does the same (+18 to +21). So their
     * supply starts this much (rpm) earlier from the first burst on, and from there it follows what they really do, down to EARLY_MAX. Simulated
     * with 40: +11 to +14, none of 540 pollen 60 too slow, and the burst is 0.14 s (11.8 V) to 0.05 s (13.2 V) faster. 20: +15; 60: +7.
     */
    public static double ADJUST_EARLY_RPM = 40, ADJUST_EARLY_MAX = 80;
    /**
     * Calm steps: after a pollen has left KNOWN times the steps above count only CALM as much, unless it leaves too slow twice or SAME_SIDE times
     * on the same side of its aim (AutoAdjust, "CONSISTENT"; CALM = 1: as before). Simulated, 900 bursts each in four situations: the waits
     * wander 40 % less (6.4 instead of 10.6 rpm), as many go in, the burst takes as long.
     */
    public static double ADJUST_CALM = 0.33, ADJUST_KNOWN = 8, ADJUST_SAME_SIDE = 5;
    /**
     * STOP AHEAD (23 Dec 2026, team: "optimize the algorithm of shooter to get 4/4 every time"). A hit is seen ~60 ms after the
     * touch, and pollen 3 needs only ~72 ms of supply behind pollen 2: a supply that stops when it sees the hit is often too
     * late, and the next pollen slips in at a slow flywheel (11-14 % of pollen 3 and 4 LOW in the simulator, the main cause of
     * a burst that is not 4 of 4). So the supply stops when the pollen it let go MUST have touched, POLLEN_STOP_MARGIN_S
     * of travel before the next one could, and waits for the hit; no hit within POLLEN_AHEAD_WAIT_S: that pollen comes late, so
     * the supply goes on in steps of POLLEN_LOOK_STEP_S (travel) and looks again, POLLEN_LOOKS_MORE times; after that it runs on
     * (a gap, a jam, no ball). The supply itself always runs at full power.
     * 25 Dec 2026, simulator fitted to the 24 Dec logs, 640 bursts each at 12.3 / 13.0 / 13.6 V: no pollen 2-4 more than 60 rpm
     * too slow in 98 / 98 / 97 % of the bursts, before (0.065, 0.05 s, no more looks) in 94 / 92 / 94 %; 0.03-0.05 s longer.
     */
    public static double POLLEN_STOP_MARGIN_S = 0.075;
    /**
     * The same while the robot drives: a little less, because a pollen stopped for nothing waits longer there. 0.035 until 25 Dec 2026: in
     * the logs of that day the next pollen slipped in ~80 ms behind, 350 rpm too slow, in 3 of 8 bursts while driving and in none of 52
     * standing. A burst while driving takes 0.2 s longer with 0.065; the team said yes to that (README "The long run of 25 Dec").
     */
    public static double POLLEN_STOP_MARGIN_WALK_S = 0.065;
    public static double POLLEN_AHEAD_WAIT_S  = 0.06;
    public static double POLLEN_LOOK_STEP_S   = 0.02;
    public static int POLLEN_LOOKS_MORE = 2;
    /**
     * How far the supply has to move the line from the touch of the pollen before ([0]: from its start) to the touch of pollen
     * 1-4: seconds at full speed on 12 V (control/FeedMotor; calib/SupplyTiming on 86 real bursts of 23-24 Dec 2026: 68, 84, 67, 65 ms).
     * Pollen 2 and 4 are set a little later than measured: the supply then stops less often before pollen 2 and 3 for nothing, and in the
     * simulator as many go in. Until 24 Dec 2026 pollen 2 had 0.072: it was stopped for ~60 ms in 11 of 12 bursts.
     */
    public static double[] POLLEN_TRAVEL_S = {0.068, 0.090, 0.067, 0.072};
    /** Pollen 1 comes at most this much (s of travel) earlier: before that, no dip of the flywheel is its touch. */
    public static double POLLEN_FIRST_EARLY_S = 0.03;
    /**
     * A "hit" sooner than this (s) after the supply starts from a standstill is no pollen. Of 279 first hits of 21-23 Dec 2026
     * the earliest real one was seen after 68 ms; one at 26 ms was the battery dip of the supply's own start, and that burst
     * then counted 4 with one pollen still inside.
     */
    public static double POLLEN_FIRST_SEEN_S = 0.055;
    /**
     * The supply and the intake: up to speed within about this time (s), standing again within this; battery current while
     * starting (falls as they speed up) and running (A). The logs of 23 Dec: the battery drops 0.8-0.9 V when the supply
     * starts, 0.4 V more with the intake's push, and the flywheel gains next to nothing meanwhile.
     */
    public static double SUPPLY_SPIN_S = 0.06, SUPPLY_STOP_S = 0.02;
    public static double SUPPLY_START_AMPS = 6.4, SUPPLY_RUN_AMPS = 1.05;
    /** Touch until the hit is seen (s). */
    public static double POLLEN_SEEN_S = 0.06;
    /**
     * After a hit, the speed reading (a 50 ms average) still falls this long (s): until then the next pollen's speed is
     * counted from the speed before the hit, less POLLEN_TAKES_RPM. Before 23 Dec 2026: the supply waited 0.03 s.
     */
    public static double POLLEN_DROP_S = 0.045;
    /** Never hold one pollen longer than this (s): flywheel can't get there (battery, rubbing). */
    public static double POLLEN_WAIT_MAX_S = 0.6;
    /**
     * Pollen 2-4 aim at most this far below the full-power speed now, so the flywheel gets there. 25 Dec 2026: simulated at 12.0 V
     * all 4 go in in 84 % of the bursts (2.3 s), with 200 in 64 % (1.9 s); from 12.2 V up it makes no difference.
     */
    public static double POLLEN_HEADROOM_RPM = 100;
    /** The same while the robot drives: the drive motors pull the battery down, so the last rpm take very long (simulated: +0.24 s per burst with 100). */
    public static double POLLEN_HEADROOM_WALK_RPM = 200;
    /**
     * Stop the supply as soon as the pollen being shot LIKELY touches the roller
     * (PollenDetector.isTouchLikely, ~20-30 ms after the touch), not when its hit is sure (~50 ms):
     * the next pollen then stays back. 19 Dec test (39 bursts): the supply stopped a median 61 ms
     * after the touch and 28 of 105 pollen 2-4 came in during the hold anyway (they left ~4100-4330,
     * IN 52%; held ones IN 66%); when it happened to stop within 40 ms, 1 of 19 did, and the pollen
     * being shot still went IN 13 of 14. How sure the flag is: see SHOT_TOUCH_ON_RPM.
     */
    public static boolean POLLEN_EARLY_STOP = true;
    /** Early stop and no sure hit within this (s): not a pollen, the supply runs on. */
    public static double POLLEN_STOP_CONFIRM_S = 0.06;
    /**
     * ... and it stops for a likely touch again only after the line has moved on this far (s of travel, POLLEN_TRAVEL_S). Nothing can
     * touch while the supply stands. 24 Dec 2026: the reading jitters by two steps, which looked like a touch again and again, and
     * the supply stood 0.42 s before pollen 1 with the flywheel at its speed.
     */
    public static double POLLEN_STOP_AGAIN_S = 0.03;
    /**
     * The hub's speed reading comes in steps of 43 rpm and jitters by +-1 step on top. The burst works with a smoothed one: the flywheel
     * model carries the speed on, the readings correct it within about this time (s). 0 = the raw reading, as before 24 Dec 2026.
     */
    public static double SHOOTER_SMOOTH_S = 0.03;
    /**
     * The reading is SHOT_SENSOR_LAG old: the burst adds what the motor has done since then. Without it the flywheel got full power
     * until the READING was there and shot 40-120 rpm over its aim on a full battery (24 Dec 2026, 13 V and more), again and again
     * while it waited. false = as before.
     */
    public static boolean SHOOTER_SEE_NOW = true;
    /**
     * ... and between pollen it gets full power until it is this far below where it should go (rpm; waiting for a burst: 15, that is
     * calmer). Simulated: with 15 here too a burst takes 0.02 s longer at 12.6 V.
     */
    public static double POLLEN_FULL_UNTIL_RPM = 0;

    // ---------------------------------------------------------------- shot detection
    // Pollen detection (tuning/PollenDetector): flywheel speed MISSING vs the model's prediction.
    // Tuned 22 Dec 2026 on the real bursts of 18-19 Dec, slowed down to 10-35 ms per loop, against the drivers' reports
    // (README "The pollen counter"). One pollen takes ~340 rpm (200-470), pollen come 70 ms apart or more.
    /** Missing RPM within the last SHOT_LOOK_S (s) that is a hit; less than SHOT_OFF_RPM in the last 20 ms ends it. */
    public static double SHOT_LOOK_S       = 0.065;
    public static double SHOT_ON_RPM       = 140;
    public static double SHOT_OFF_RPM      = 20;
    /** The measured RPM must really fall this much (hub steps are 42.9 rpm). */
    public static double SHOT_MIN_FALL_RPM = 100;
    /** Pollen right behind each other: one more for every SHOT_POLLEN_RPM missing, counted when SHOT_NEXT_RPM of it are there. */
    public static double SHOT_POLLEN_RPM   = 310;
    public static double SHOT_NEXT_RPM     = 125;
    /** The same when the supply has not run far enough to bring another one: only clearly two. */
    public static double SHOT_NEXT_SURE_RPM = 220;
    /**
     * 60 ms after a hit the flywheel must have lost at least this share of what a pollen normally takes, or it was no pollen and the count goes back
     * (14 real logs of 23-24 Dec 2026: 564 real pollen lost 187 rpm or more, most of 59 false hits under 150: the reading jitters by 34 rpm). 0 = every hit counts.
     */
    public static double SHOT_REAL_SHARE   = 0.55;
    /** Two pollen are never counted closer than this (s): the same pollen still drags the wheel (double counts came after 56-59 ms). */
    public static double SHOT_MIN_GAP_S    = 0.068;
    /** The hub's velocity reacts this late (s) to a power change (~50 ms average). */
    public static double SHOT_SENSOR_LAG   = 0.03;
    /**
     * Early touch (PollenDetector.isTouchLikely): the missing speed in 20 ms passes SHOT_TOUCH_ON_RPM
     * and the RPM has fallen SHOT_TOUCH_FALL_RPM (3 speed steps) under its last-80-ms high. Seen
     * ~30-40 ms after the pollen touches; a sure hit (SHOT_ON_RPM, SHOT_MIN_FALL_RPM) ~50 ms after.
     * 24 Dec 2026: 40 / 85 (2 steps) -> 60 / 100. The reading jitters by 2 steps by itself: 76 real bursts of 23-24 Dec had 3.8 false
     * touches each, now 0.6, and 243 of 248 pollen are still seen early (before: 246).
     */
    public static double SHOT_TOUCH_ON_RPM   = 60;
    public static double SHOT_TOUCH_FALL_RPM = 100;
    /** A hit only counts if the supply was feeding within this many seconds. */
    public static double SHOT_FEED_WINDOW  = 0.5;

    // ---------------------------------------------------------------- Pit Check ("33541: Pit Check")
    /**
     * Wheels free (on a cart). The powers are low; only the flywheel gets fast. Limits from the logs of 22 and 23 Dec 2026: the flywheel
     * reaches 3000 rpm in 0.38 s (slowest of 168: 0.68), the battery drops 0.75 to 1.3 V meanwhile (84 starts, the worst 2.1 V). The
     * supply loses about 400 rpm to rubbing, so it should turn at about 570 at this power.
     */
    public static double PIT_DRIVE_POWER = 0.2, PIT_INTAKE_POWER = 0.4, PIT_SUPPLY_POWER = 0.6, PIT_SUPPLY_MIN_RPM = 250;
    public static double PIT_SHOOTER_RPM = 3000, PIT_SHOOTER_OFF_RPM = 150, PIT_SHOOTER_S = 1.5, PIT_BATTERY_DROP_V = 1.7;
    /** A motor runs this long each way (s) with a pause between; below PIT_NO_AMPS (A) it is said to get no current. A servo's way (s). */
    public static double PIT_RUN_S = 1.0, PIT_PAUSE_S = 0.3, PIT_NO_AMPS = 0.05, PIT_SERVO_S = 1.2;
    /** Standing still the heading may move this much (deg) in PIT_GYRO_S (s); each pod must count this far (in) both ways. */
    public static double PIT_GYRO_DEG = 0.3, PIT_GYRO_S = 3, PIT_POD_IN = 4;
    /** The camera: its chip at most (C), pictures per second at least, and how long it may take to answer (s). */
    public static double PIT_CAMERA_C = 75, PIT_CAMERA_FPS = 10, PIT_CAMERA_S = 8;

    // ---------------------------------------------------------------- Auto Calibrate ("33541: Auto Calibrate", calib/)
    /**
     * It drives at most CAL_IPS (in/s), near a wall CAL_WALL_IPS, with at most CAL_POWER, and presses against the wall with CAL_PRESS for
     * CAL_PRESS_S (s) so that it stands flat on it. CAL_OUT_IN: how far it goes away from the wall. CAL_TURNS: whole turns each way.
     */
    public static double CAL_IPS = 14, CAL_WALL_IPS = 6, CAL_POWER = 0.5, CAL_PRESS = 0.45, CAL_PRESS_S = 0.9, CAL_OUT_IN = 24;
    public static int CAL_TURNS = 4;
    /** Standing for CAL_STILL_S (s) the gyro may drift by CAL_DRIFT_DEG_MIN (deg a minute). The way for the tape measure (in). */
    public static double CAL_STILL_S = 8, CAL_DRIFT_DEG_MIN = 2, CAL_TAPE_IN = 48;
    /** The supply's timing from the last bursts: at least so many with all 4, and changed only if it is off by more than this (s). */
    public static int CAL_BURSTS = 12;
    public static double CAL_TRAVEL_OFF_S = 0.015;

    // ---------------------------------------------------------------- the end of the match
    /**
     * TeleOp is MATCH_TELEOP_S long (Competition Manual, 10.4). Both gamepads rumble twice before its end (control/MatchEnd): END_LAST_ROUND_S
     * before it (a round, from one burst to the next, took 25.6 s on average in the runs of 26 Dec, and then it has to park) and END_PARK_S before it.
     */
    public static double MATCH_TELEOP_S = 120, END_LAST_ROUND_S = 30, END_PARK_S = 10;

    // ---------------------------------------------------------------- autonomous
    /** A burst in Auto ends at the latest this long (s) after the supply started (fewer preloaded, or some not counted). */
    public static double AUTO_FEED_TIME = 3.0;
    /** The motors are off this long (s) after START: no powered movement after Auto (rule G403). */
    public static double AUTO_STOP_S = 29.8;
    /** INIT warns below this battery voltage. A full one rests at 12.8 V or more; every 1 V less is ~8 % less speed everywhere. */
    public static double AUTO_BATTERY_V = 12.4;
    /**
     * "33541 Auto" drives an auto from the field web page (control/Auto, control/PathPlan, control/PathFollower). The
     * numbers are tuned in the simulator with the real follower code (PathSim in the tests), on the 6 aluminium robots that
     * drive like ours in the logs of 22 Dec and checked on the 10 wooden ones. The page's speed (percent) scales the top speed.
     *
     * PATH_POWER: motor power the plan counts on (less than 1 leaves the rest for corrections). PATH_TURN_MAX: fastest turn on the way (rad/s).
     * PATH_ACCEL / BRAKE / SIDE_IPS2: speeding up, braking, and in curves (in/s2). PATH_CUT_IN: a corner is cut by about this much (in).
     */
    public static double PATH_POWER = 1.0, PATH_TURN_MAX = 2.5;
    public static double PATH_ACCEL_IPS2 = 85, PATH_BRAKE_IPS2 = 115, PATH_SIDE_IPS2 = 50, PATH_CUT_IN = 1.5;
    /**
     * PATH_KP: back to the path, in/s per inch off it, at most PATH_BACK_MAX_IPS. PATH_KV: correction per in/s too slow or too fast
     * (1 = as if the robot were that much slower than it should be). PATH_LEAD: share of the drive's lag that is
     * pushed ahead of. PATH_DELAY_S: age of the position when the power arrives. PATH_AHEAD_IPS: the asked speed runs ahead of the real one by this
     * much at most. PATH_CREEP_IPS: slowest asked speed.
     */
    public static double PATH_KP = 6.5, PATH_BACK_MAX_IPS = 25, PATH_KV = 2.0, PATH_LEAD = 0.7;
    public static double PATH_DELAY_S = 0.03, PATH_AHEAD_IPS = 10, PATH_CREEP_IPS = 6;
    /**
     * Shooting and loading on the way (control/PathEvents). PATH_SPINUP_S: the flywheel starts this long before a shooting point.
     * PATH_AIM_MAX_S: not aimed after this long at the point, it shoots anyway. PATH_INTAKE_MORE_S: intake and supply run on
     * this long after the point they were on for. PATH_LAST_GAP_S: 3 pollen counted and none for this long: the burst is over (in
     * the logs of 19-21 Dec the 4th came at most 1 s after the 3rd). PATH_SHOT_S: only for the page's time, a stop with a burst.
     */
    public static double PATH_SPINUP_S = 1.5, PATH_AIM_MAX_S = 2.0, PATH_INTAKE_MORE_S = 0.3, PATH_LAST_GAP_S = 1.0, PATH_SHOT_S = 1.9;
    /**
     * PRESS TO LOAD (25 Dec 2026, team: "auto now goes too soft on some position, not achieving it"): where it waits to load at a wall or a flower, the
     * robot drives on until it touches and keeps pushing while it loads, instead of standing at the drawn point. It pushes with PATH_PRESS_POWER,
     * at a flower with PATH_PRESS_FLOWER_POWER (the arms' tips are at the wall there), and never goes further than PATH_PRESS_IN (in) past the point.
     * A little more since 25 Dec 12:40 (team: "garden need just a little bit more push, and flower need to push harder"): 0.5 and 0.3 before.
     * In a corner (a side wall within PATH_PRESS_IN too) it also pushes to that side with PATH_PRESS_SIDE_POWER: the garden's 4 pollen lie in a line that
     * starts in the corner (manual), and the intake only reaches the last one when the robot's side is at the wall. The team's good example, 24 Dec 14:03:
     * 0.4 forward and 0.36 to the side, all 4 in.
     * Until 25 Dec 09:16 it pushed by accident: it thought it stood 2-3 in too near to the hive, so the point was in the wall. Power 0.55-0.7 for
     * 1 s: 3 pollen in 0.7 s, both times. With the right position it stood 1.4-2 in off the wall, motors off: 0, 2 and 3 in 2 s. The drivers push with
     * 0.47-0.49 (13 times at the audience and the red wall, 24-25 Dec).
     */
    public static double PATH_PRESS_POWER = 0.6, PATH_PRESS_FLOWER_POWER = 0.4, PATH_PRESS_SIDE_POWER = 0.3, PATH_PRESS_IN = 4;
    /**
     * No new ball for PATH_BUMP_AFTER_S while it pushes to load: it lets go for PATH_BUMP_S and pushes again, like the drivers. At a flower the motors are
     * just off for it: the drivers' pollen came right after they let go (2 a second, pushing steadily 1.3; Auto pushed steadily: 1 in 4 s, 25 Dec 12:18).
     * At a wall it backs off with PATH_BUMP_POWER (simulated: 1-2 in, touching again after 0.4 s): that frees a stuck ball and lets the robot straighten. PATH_BUMP_S = 0: never.
     * At a flower it pushes only PATH_BUMP_FLOWER_AFTER_S (25 Dec 13:45, the team: "change the flower part"; 0.5 before): in the logs of 13:20 and 13:30 all 3
     * pollen came within 0.2 s after a new push began, 2 of 10 pushes brought some. The robot springs back 0.5 in and is at the wall again after 0.13-0.18 s.
     */
    public static double PATH_BUMP_AFTER_S = 0.5, PATH_BUMP_FLOWER_AFTER_S = 0.3, PATH_BUMP_S = 0.25, PATH_BUMP_POWER = 0.45;
}
