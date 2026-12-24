import org.firstinspires.ftc.teamcode.control.*;
import org.firstinspires.ftc.teamcode.tuning.*;
import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import java.io.File;
import java.util.*;

/**
 * Physics simulator of a 33541 burst for the PUSH-WHEEL robot (17 Dec 2026), running the REAL
 * robot code (BurstController: no supply stops, no slow feed since 18 Dec; PollenDetector, FlywheelModel,
 * ShotWindow learning from the simulated gamepad 2 reports, PIDF) in simulated time.
 *
 * Plant, from the push-wheel logs of 17 Dec (runs 013210..022453):
 *   flywheel   d(rpm)/dt = (FREE12 * u * V/12 - rpm) / TAU   (hub's learned model: 4784 rpm, 0.32 s);
 *              coasts (FLOAT) to 500 rpm with tau 1.65 s
 *   battery    V = VOC - 1.6*u*(1 - rpm/top) - 0.55*supply - 0.30*pollen in contact + noise
 *   sensor     50 ms average of the true speed, 42.86 rpm steps, new value every 10-18 ms
 *   feed       pollen 1: 0.14 s + |N|*0.06 after the supply starts, 15% of bursts 0.15-0.45 s later
 *              pollen 2: already in the push wheel: 92 +- 15 ms after pollen 1 whatever the supply does
 *              pollen 3 / 4 move only while the supply runs (22 ms to restart after a stop) and are
 *              committed once they reach the push wheel: 100 / 193 ms of running after pollen 1;
 *              then 66 ms to the roller whatever the supply does
 *              (reproduces 74 / 121 / 146 ms before pollen 3 for no / 25 / 50 ms pollen-3 waits and
 *              93 / ~265 / ~220 ms before pollen 4 for no / 80 / 40 ms last waits, as logged)
 *   pollen     each takes DROP rpm out of the flywheel over CONTACT s  (x -Ddropx for the new build)
 *   landing    lands as if it left at  robot-seen speed + SHIFT[k] + Normal(0, SIGMA); IN if LO..HI
 *              (+ -Dwin=rpm moves the whole window: new launch angle); pollen 3 LOW if pollen 4
 *              leaves > 150 rpm faster (it catches pollen 3 in the air)
 *
 * Calibrated 17 Dec 2026 against run 015145 (seen below pollen 1: real 283/780/755, sim ~300/730/760;
 * IN per burst: real 1.86, sim 1.8). Landing window fitted to 55 reported push-wheel pollen (pwfit.py).
 * CAD of the next build (more squeeze at the roller): try -Ddropx=1.3..1.6 and -Dwin=-300..+300.
 *
 * Build + run (from the repo root, Git Bash; compiles the robot code against the FTC SDK jars that
 * Gradle downloaded):
 *   sh tools/physim/run.sh learn 40 1 12.9 -Ddropx=1.25 -Dlo=4360 -Dhi=5160 -Dsigma=120 -Dbias=4,260,50,-25
 * Recalibrated 17 Dec 2026 (evening) for the NEW build, 28 complete bursts of runs 054837/055458:
 *   -Ddropx=1.25 -Dlo=4360 -Dhi=5160 -Dsigma=120 -Dbias=4,260,50,-25 (VOC 12.9)
 *   real: seen below p1 286/843/804, gaps 82/138/234 ms, ~2.3 IN/burst; sim: ~360/800/850, 2.0-2.2.
 *   Plans (6 seeds x 40 bursts, last half): no waits 1.9 IN/burst (pollen 3/4 never IN, 263 ms);
 *   waits 50/40 ms (the robot's) 2.1; waits 200/80 ms 3.1 (624 ms); 300/120 ms 3.3 but collides on
 *   a fresh battery.
 * Recalibrated 18 Dec 2026 (defaults now): DETECTED timing of 54 bursts of 17 Dec evening
 *   (start->hit1 147, hit1->hit2 82, hit1->hit3 218, hit3->hit4 233 ms; sim 141-152 / 83-92 /
 *   224-238 / 228-236) with contact 25 ms, pollen 2 65 ms after pollen 1 (contact), F0 0.07,
 *   TRAVEL 0.050, C4 0.185, dropx 1.25 (24-25 g pollen). Landing fitted on the TRUE speed at contact
 *   (seen minus the simulated seen-true bias 10/360/-58/-17) of 118 reported pollen: IN 4320-4960,
 *   sigma 200, pollen 4 lands as if 160 rpm slower (AIC best of 4 models). Started from the real
 *   window, the old burst gives 1.55 IN/burst on the 17 Dec flywheel = the real 1.55.
 *   Aimed burst vs old: README-33541.md.
 * usage: PhySim2 mode bursts seed VOC [logFile]     mode = learn (every burst reported) | calib | win
 *   -Dland=seen: land on the robot-seen speed (old)
 *   -Ddropx=1.25 -Dwin=0 -Dquiet=1
 *   -Dplant=today (18 Dec calibration) -Drobotmodel=dec17|today|A,B,C (robot's saved model, if stale)
 *   -Dcold=1 (shooter off between bursts)  -Dtight=0.08 (pollen 3 right behind pollen 2)
 *   -Dcollide=s (pollen 4 knocks pollen 3 only within s)  -Dhead1=rpm (BURST_START_HEADROOM_RPM)
 *   -Dwindow=file (start from a saved window)  -Ddebug=1  -Dall=1 (every burst, with timing)
 *   -Dtrace=n (burst n step by step)  -Dlate3=0.09 -Dlate4=0.14 (late pollen as on 17 Dec)
 *   -Dtail3=p (pollen 3 and 4 need 20-50 ms more supply running: stress test)
 *   -Dweak=f (with -Dplant=today: the motor pushes only f x what the robot's model says)
 *   -Dbattrim=rpm (BATTERY_START_RPM_PER_V; 0 = no high-battery trim)
 *   -Drange=in [-Dbearing=deg] (22 Dec): shoot from this distance to the opening. The robot adds
 *     DistanceSpeed to its aims, and the landing window moves by the table's change + -Dshoterr=rpm
 *     (how wrong the table is there; with mode learn the reports must find it)
 *   -Dwbuild=name (SHOT_WINDOW_BUILD; not dec19 = a fresh window, no 19 Dec seed)
 *   -Dvread=0.25 (battery read every 0.25 s, as
 *   Robot.java)
 *   -Dpush=s (23 Dec: INTAKE_PUSH_S, 0 = no push)  -Dagain=s (INTAKE_PUSH_AGAIN_S)  -Disag=x (the intake's current times x)
 *   -Dhang=p (in p of the bursts pollen 4 hangs between intake and supply until the intake has pulled it 0.03-0.2 s at
 *   full speed: a guess; the log of 14:03 only says that it stayed there in 6 of 14)
 *   -Dssagon=1 -Dssag=V (the supply's battery sag only while the supply runs)
 *   24 Dec, evening: -Dwait=1 (with -Dcold=1: spin-up, overshoot, how steady it waits; off aim per pollen)
 *   -Dwheelamps=0 (the flywheel's battery sag as before: too small between full power and holding)
 *   -Dpdelay=0 (a planned power works at once, not from the next loop on)
 *   -Dvpush=rpm per V (a battery above 12.4 V throws that much faster at the same speed)
 * Today's flywheel, 13.0 V, cold, real window (README-33541.md: seeds 900-947 x 120 bursts, last half):
 *   sh tools/physim/run.sh learn 120 900 13.0 -Dplant=today -Dcold=1 -Dlo=4320 -Dhi=4960 -Dsigma=200
 *      -Dbias=0,0,0,-160 -Dcollide=0.35 -Dtight=0.08 -Dlate3=0.09 -Dlate4=0.14
 *      -Dwindow=backups/v17dec-learned/33541_shooter_window.txt
 */
public class PhySim2 {
    // ------------------------------------------------------------ 19 Dec 2026 build (default)
    // -Dbuild=dec19 (default) | dec17. CAD "Car.step" (RobotConstants, shooter physics notes):
    //  - FEED: the push wheel is driven (chain from the front stack), so EVERY pollen moves only
    //    while the supply runs: pollen k (k >= 2) touches the roller after -Dg19 (+- -Dg19s) s of
    //    supply running after pollen k-1 touched it (column spacing; the 18 Dec nonstop logs: hits
    //    65-90 ms apart), plus LAG to restart after a stop. No "pollen 2 comes anyway", no tight.
    //  - FITTED to the 19 Dec robot logs (26 reported bursts, 19 Dec 01:47-02:04, nonstop burst,
    //    12.1-13.3 V): pollen seen 74 / 171 / 243 / 310 ms after the supply start (gaps 97 / 72 /
    //    67 +- 9 ms: -Dg19), seen speeds dropping 290 / 178 / 206 rpm.
    //  - LANDING (fit of the 80 reported pollen on their TRUE speed = read speed minus the reading's
    //    lag in the nonstop burst, 11 / 67 / 139 / 118 rpm from this sim): window 4278-4598 rpm,
    //    edges -Dsigma 117, and 27% of the pollen land at random whatever the speed (-Drandom: LOW /
    //    IN / HIGH a third each). Fits better than on the read speed (4331-4628, sigma 68, 32%:
    //    logL -62.7 vs -60.9) and than a plain Gaussian scatter (sigma 354, logL -69.4). Per-pollen
    //    shifts (-Dshift=122,0,-103,-174 -Dlo=4236 -Dhi=4683 -Dsigma=148 -Drandom=0.25) fit only a
    //    little better (logL -59.2 with 3 more numbers).
    //  - SHOT: the CAD has the roller pinching the pollen against the front stack, which would add
    //    ~1100 rpm-worth: the logs say NO (the window stayed where the 18 Dec one was), so -Dstack
    //    defaults to 0 (try -Dstack=300: the window then moves with the supply speed / battery).
    //  - FLYWHEEL (-Dplant=dec19, default): the hub's "Shooter Test + Log" calibration of 19 Dec
    //    01:54: A 12281.39, B 2563.13, C 158.58 (full power 4730 rpm at 12 V), burst gap 0.11585;
    //    the robot's model is the same.
    //  - The robot starts from its 19 Dec seed window (ShotWindow: the same 26 reports).
    static final boolean B19 = !System.getProperty("build", "dec19").equals("dec17");
    static final double STACK = d("stack", 0), G19S = d("g19s", 0.009), RANDOM = d("random", 0);   // random landings: 0 (21 Dec: the team expects none since the screws)
    static final double[] G19 = Arrays.stream(System.getProperty("g19", "0.097,0.072,0.067").split(",")).mapToDouble(Double::parseDouble).toArray();
    // -Dg19run=a,b,c (21 Dec): supply running per pollen when the supply did NOT stop before it (the
    // nonstop logs: 0.097,0.072,0.067); -Dg19 is then the need when it DID stop (the 18:23 per-pollen
    // fit), so a stop and restart costs g19 - g19run of extra running (the stack settles back).
    static final double[] G19RUN = System.getProperty("g19run") == null ? null
            : Arrays.stream(System.getProperty("g19run").split(",")).mapToDouble(Double::parseDouble).toArray();
    static final Random rnd3 = new Random(Long.getLong("seed3", 77));
    static double sumWait = 0; static int nWait = 0; static double[] sumWaitK = new double[4]; static int[] nWaitK = new int[4];
    // Supply stop (19 Dec test): after a hold starts the stack still moves for COAST s (brake, stack
    // momentum), plus one robot loop FC_DELAY when FeedControl sets the supply before the burst
    // update (-Dfcsame=0, the code before the early stop). Fitted: COAST 5 ms gives the robot's 27% of
    // pollen 2-4 coming in during a hold with the old code (-Dearly=0 -Dfcsame=0). The sim makes such
    // a pollen cost more than the robot did (robot: IN 52% vs 66% held).
    static final double COAST = d("coast", 0.005), FC_DELAY = d("fcdelay", 0.010);
    static final boolean FC_SAME = d("fcsame", 1) > 0;
    static int slipHold = 0, slipRun = 0, nNext = 0;
    static final List<Double> touchStop = new ArrayList<>();
    // supply restart -> contact, pollen 2-4 (k = 1..3): compare with the robot log (touch = hit seen - 45 ms)
    static final double[] restartT = new double[4];
    static final List<List<Double>> travelK = Arrays.asList(new ArrayList<>(), new ArrayList<>(), new ArrayList<>(), new ArrayList<>());
    static final boolean[] stackAt = new boolean[4], stopCost = new boolean[4];
    static final double[] vfAt = new double[4];
    static double FREE12 = d("free", 4784), TAU = d("tau", 0.319), COAST_TAU = 1.65, FLOOR = 500;
    // 19 Dec build: dropx 0.65 gives the logs' 674 rpm from pollen 1 to 4 in the nonstop burst.
    static final double DROPX = d("dropx", B19 ? 0.65 : 1.25);
    // 23 Dec (new grip layer): -Ddropk=a,b,c,d: pollen 1-4 take that many times DROP; -Ddrops=0.1: +- share from pollen to
    // pollen; -Dwear=x,n: the first burst's pollen take x times as much, falling to 1 times within n bursts (n 0: always x)
    static final double[] DROPK = Arrays.stream(System.getProperty("dropk", "1,1,1,1").split(",")).mapToDouble(Double::parseDouble).toArray();
    static final double DROPS = d("drops", 0.1);
    static final double[] WEAR = Arrays.stream(System.getProperty("wear", "1,0").split(",")).mapToDouble(Double::parseDouble).toArray();
    static final boolean ROW = System.getProperty("row") != null;
    static double wear() { return WEAR[1] <= 0 ? WEAR[0] : 1 + (WEAR[0] - 1) * Math.max(0, 1 - (burstNo - 1) / WEAR[1]); }
    static double DROP = d("drop", 520) * DROPX, CONTACT = d("contact", 0.025);
    static double VOC = 13.1, SENSOR_AVG = 0.050;
    static double LO = d("lo", B19 ? 4278 : 4500) + d("win", 0), HI = d("hi", B19 ? 4598 : 5180) + d("win", 0), SIGMA = d("sigma", B19 ? 117 : 310);
    static double[] SHIFT = Arrays.stream(System.getProperty("shift", "0,0,0,0").split(",")).mapToDouble(Double::parseDouble).toArray();
    static double C3 = d("c3", 0.100), C4 = d("c4", 0.185), TRAVEL = d("travel", 0.050), LAG = d("lag", 0.022), SUPPLY_SAG = d("ssag", B19 ? 0.5 : 0.30);
    // New build (17 Dec evening): pollen 2 82 +- 13 ms after pollen 1, pollen 1 ~134 ms after the start
    static double G2M = d("g2m", 0.065), G2S = d("g2s", 0.013), F0 = d("f0", B19 ? 0.022 : 0.07), FS = d("fs", B19 ? 0.007 : 0.04);
    // Landing on the TRUE exit speed + BIAS[k] (robot-seen minus true, measured with the normal waits):
    // the robot-seen speed is a 50 ms average and is wrong in a different way when pollen come closer.
    static boolean LAND_TRUE = !System.getProperty("land", "true").equals("seen");
    static double[] BIAS = Arrays.stream(System.getProperty("bias", "0,0,0,0").split(",")).mapToDouble(Double::parseDouble).toArray();
    static double sumDur = 0; static double[] sumSeenTrue = new double[4]; static int nSeenTrue = 0;
    // True flywheel. -Dplant=today: the 18 Dec "Shooter Test + Log" calibration in the robot model's
    // own form dw/dt = A*u*V/12 - B*w/1000 - C (top 4937 rpm at 12.6 V); default: the 17 Dec fit.
    static final String PLANT = System.getProperty("plant", B19 ? "dec19" : "dec17");
    static final boolean P19 = PLANT.equals("dec19");
    static final boolean TODAY = P19 || PLANT.equals("today");
    // -Dweak=f: the true motor pushes only f times as hard as the robot's model says (rubbing roller)
    // -Dmotors=n: n shooter motors on the roller (the push and the motors' back-EMF drag grow n x;
    // flywheel friction and inertia stay). The robot's model matches, as after a Shooter Test.
    static final double MOTORS = d("motors", 1);
    // -Dpa= -Dpb= -Dpc=: the true flywheel from a Shooter Test (e.g. 19 Dec 18:22: 13272.8 2781.9 104.6)
    static final double PA1 = d("pa", P19 ? 12281.39 : 13382.54), PA0 = PA1 * MOTORS;
    static final double PA = PA0 * d("weak", 1),
            PB = d("pb", P19 ? 2563.13 : 2823.26) + (MOTORS - 1) * PA1 * 1000 / 6000, PC = d("pc", P19 ? 158.58 : 112.665);
    // -Dgear=g (with -Dplant=today): the flywheel turns g x as fast as the motor (now 1: 10T -> 10T).
    // The motor's back-EMF part of PB (a 6000 rpm motor: PA / 6000 per rpm) shrinks by g^2, the
    // push by g; the rest of PB and PC is flywheel friction and stays. Encoder steps grow by g.
    // The robot's model is the geared one, as after a Shooter Test calibration.
    static final double GEAR = d("gear", 1.0), PB_EMF = PA0 * 1000 / 6000;
    static final double PAG = PA / GEAR, PBG = PB_EMF / (GEAR * GEAR) + (PB - PB_EMF);
    // -Dcold=1: shooter off between bursts (as the team shoots): A, then the trigger 0.8-2.6 s later
    // (logs: 1.55 +- 0.4 s). Default: 2 s at the target first.
    static final boolean COLD = System.getProperty("cold", "0").equals("1");
    // -Dauto=burst: each burst is a new run like 33541 Auto shooting its preload: flywheel at rest, a new BurstController
    // (window from the file, nothing learned), trigger held from the start.
    static final String AUTO = System.getProperty("auto", "");
    static double sumBurstS = 0; static int nBurstS = 0;
    static final List<Double> rtList = new ArrayList<>();   // trigger -> pollen 4 contact, s, every burst
    // -Dinertia=k: a k x heavier flywheel (k x slower to speed up and to coast, 1/k the speed lost
    // per pollen). The robot's model is scaled to match, as after a Shooter Test calibration.
    static final double INERTIA = d("inertia", 1.0);
    // -Dtight=p: share of bursts where pollen 3 sits right behind pollen 2 (logs: ~8%, 55-60 ms gap)
    static final double TIGHT = d("tight", 0);
    // Late pollen (17 Dec logs, old burst): pollen 3 came 50-180 ms later than usual in 5 of 53
    // bursts, pollen 4 50-150 ms (one 300) in 8 of 58 - after it was already pushed in (slow
    // travel). -Dlate3=0.09 -Dlate4=0.14. -Dtail3=p: pollen 3 (and pollen 4 behind it) needs
    // 20-50 ms more supply running (stress test; not seen in the logs). Own random numbers, so
    // runs without them stay as before.
    static final double LATE3 = d("late3", 0), LATE4 = d("late4", 0), TAIL3 = d("tail3", 0);
    static Random rnd2;
    static double rtToLast = 0; static int nRt = 0;
    static double[] sumTrue = new double[4], sumTrue2 = new double[4]; static int nTrue = 0;

    static double d(String k, double def) { return Double.parseDouble(System.getProperty(k, String.valueOf(def))); }

    static Random rnd;
    static double t = 0, rpm = 4900, power = 0, volts = 13.0, meas = 4900, nextMeas = 0;
    // -Dvread=s: the robot reads the battery only every s seconds (Robot.java: 0.25); 0 = every loop.
    // -Dssagon=1: the supply's battery sag (-Dssag) only while the supply motor runs, not the whole burst.
    static final double VREAD = d("vread", 0);
    static final boolean SSAG_ON = d("ssagon", 0) > 0;
    static double rvolts = 13.0, nextVread = 0;
    static final ArrayDeque<double[]> hist = new ArrayDeque<>();
    static double contactLeft = 0, contactRate = 0;
    static PIDFController pid;
    static FlywheelModel model;
    static BurstController burst;
    static ShooterLog log;
    static PollenLog pollenLog;
    static double planned = Double.NaN, target = 4900;

    // -Dloop=s (22 Dec): the robot's loop time, e.g. 0.025 as with the drive; the default is 3.6 ms
    static final double LOOP = d("loop", 0);

    // The intake push (23 Dec): its motor runs up in ~60 ms (the same one in the supply: 700 of 1620 rpm 50-100 ms after the
    // start) and draws up to its 9.2 A stall current meanwhile, then 1.5 A; the battery and wires have 0.166 ohm.
    static final IntakePush push = new IntakePush();
    static final double ISAG = d("isag", 1), HANG = d("hang", 0);
    static Random rndHang;
    static double pushing = 0;
    // -Dgate=1 (23 Dec): the line starts back at the gate: pollen 1 comes after -Df0 (+- -Dfs) s of supply RUNNING (log of 14:03: 0.14, 0.03)
    static final boolean GATE = d("gate", 0) > 0;
    // -Dsamps=x (instead of -Dssag): the supply draws its start current x times at every start, like the intake (log of 14:03:
    // the battery drops 0.8-1.1 V at the start: x = 0.7)
    static final double SUPPLY_AMPS = d("samps", 0);
    static double supplySpeed = 0;
    // -Dline=a,b,c,d (23 Dec): every pollen needs that much travel of the line (s at full speed, 12 V; +- -Dg19s), moved by a
    // motor that needs -Dspin s to get up to speed at every start and follows the battery (45 real bursts: 0.072 each, 0.06 s).
    // Replaces -Dgate, -Dg19, -Dg19run. The robot reads the battery every -Dvread s and carries it on with the currents it
    // knows: the shooter's, with -Dknow=1 (since 23 Dec evening) the supply's and the intake's too.
    static final double[] LINE = System.getProperty("line") == null ? null
            : Arrays.stream(System.getProperty("line").split(",")).mapToDouble(Double::parseDouble).toArray();
    static final double SPIN = d("spin", 0.06);
    static final boolean KNOW = d("know", 1) > 0;
    // -Dmnoise=rpm (24 Dec): the hub's reading jitters by that much besides its 42.9 rpm steps
    static final double MNOISE = d("mnoise", 0);
    static final Random rndNoise = new Random(4711);
    static double lineMoved = 0, ampsAtRead = 0, readVolts = 0, seenSupply = 0, seenIntake = 0;
    static double shooterAmps() {
        double r = NOMINAL_VOLTAGE / MOTOR_STALL_AMPS, ke = (NOMINAL_VOLTAGE - MOTOR_FREE_AMPS * r) / (MOTOR_FREE_RPM * 2 * Math.PI / 60);
        return power * (power * rvolts - ke * meas / SHOOTER_GEAR_RATIO * 2 * Math.PI / 60) / r;
    }
    // The flywheel's own pull on the battery by the motor's datasheet (24 Dec evening logs: 13.73 V at rest, 12.2 when it starts, 13.19 at
    // full power near the aim, 13.55 holding it). -Dwheelamps=0: as before, hardly any difference between full power and holding.
    // -Dvpush=rpm per V: a higher battery pushes harder while the pollen touches (contact 50 ms x A/12: ~50 rpm/V, against the 12.4 V the reports were made at)
    // The robot sets a planned power at the start of the next loop, after reading the speed (-Dpdelay=0: at once, as before 24 Dec evening)
    static final boolean PDELAY = d("pdelay", 1) > 0;
    static double pending = 0;
    static final double VPUSH = d("vpush", 0);
    static final double[] voltAt = new double[4], aimNow = new double[4];
    static final List<List<Double>> offT = new ArrayList<>(), offS = new ArrayList<>();
    static { for (int k = 0; k < 4; k++) { offT.add(new ArrayList<>()); offS.add(new ArrayList<>()); } }
    static final boolean WHEEL_AMPS = d("wheelamps", 1) > 0;
    static double wheelAmps() {
        double r = NOMINAL_VOLTAGE / MOTOR_STALL_AMPS, ke = (NOMINAL_VOLTAGE - MOTOR_FREE_AMPS * r) / (MOTOR_FREE_RPM * 2 * Math.PI / 60);
        return power * (power * volts - ke * rpm / SHOOTER_GEAR_RATIO * 2 * Math.PI / 60) / r;
    }
    static double motorAmps(double p, double speed) { return p <= 0 ? 0 : p * (6.4 * Math.max(0, p - speed) + 1.05); }
    static double intakeSpeed = 0, hangs = 0;

    static double top(double v) { return TODAY ? (PAG * v / 12 - PC) * 1000 / PBG : FREE12 * v / 12; }

    static void loop(boolean feeding, boolean held, String stage) {
        double dtLoop = LOOP > 0 ? LOOP * (0.8 + 0.4 * rnd.nextDouble()) : 0.0036 + (rnd.nextDouble() - 0.5) * 0.0008;
        int n = Math.max(9, (int) (dtLoop / 0.0005));
        for (int i = 0; i < n; i++) {
            double dt = dtLoop / n;
            double acc = power <= 0.02 ? -(rpm - FLOOR) / COAST_TAU
                    : TODAY ? PAG * power * volts / 12 - PBG * rpm / 1000 - PC : (top(volts) * power - rpm) / TAU;
            rpm += acc * dt / INERTIA;
            if (contactLeft > 0) { double dd = Math.min(contactLeft, contactRate * dt); rpm -= dd; contactLeft -= dd; }
            t += dt;
            intakeSpeed += (pushing > 0 ? (pushing - intakeSpeed) / 0.06 : -intakeSpeed / 0.02) * dt;
            supplySpeed += (feeding && supplyOn ? ((LINE != null ? volts / 12 : 1) - supplySpeed) / SPIN : -supplySpeed / 0.02) * dt;
            lineMoved += supplySpeed * dt;
            if (hangs > 0) hangs -= intakeSpeed * dt;
            hist.addLast(new double[]{t, rpm});
            while (hist.peekFirst()[0] < t - SENSOR_AVG) hist.removeFirst();
        }
        if (t >= nextMeas) {
            double s = 0;
            for (double[] h : hist) s += h[1];
            meas = Math.round((s / hist.size() + (MNOISE > 0 ? MNOISE * rndNoise.nextGaussian() : 0)) / (42.857 * GEAR)) * (42.857 * GEAR);
            nextMeas = t + 0.010 + rnd.nextDouble() * 0.008;
        }
        boolean sagging = SSAG_ON ? feeding && supplyOn : feeding;
        volts = VOC - (WHEEL_AMPS ? 0.166 * Math.max(0, wheelAmps()) : 1.6 * power * Math.max(0, 1 - rpm / top(VOC))) - (SUPPLY_AMPS <= 0 ? sagging ? SUPPLY_SAG : 0 : feeding && supplyOn ? SUPPLY_AMPS * 0.166 * (9.2 * (1 - supplySpeed) + 1.5) : 0)
                - (pushing > 0 ? ISAG * 0.166 * pushing * (9.2 * Math.max(0, pushing - intakeSpeed) + 1.5) : 0)
                - (contactLeft > 0 ? 0.30 : 0) + (rnd.nextDouble() - 0.5) * 0.06;
        if (LINE != null) {
            boolean on = feeding && supplyOn;
            seenSupply += ((on ? rvolts / 12 : 0) - seenSupply) * Math.min(1, dtLoop / (on ? 0.06 : 0.02));
            seenIntake += (pushing * rvolts / 12 - seenIntake) * Math.min(1, dtLoop / (pushing > 0 ? 0.06 : 0.02));
            double amps = shooterAmps() + (KNOW ? motorAmps(on ? 1 : 0, seenSupply) + motorAmps(pushing, seenIntake) : 0);
            if (t >= nextVread) { readVolts = volts; ampsAtRead = amps; nextVread = t + VREAD; }
            rvolts = Math.max(6, Math.min(15, readVolts - 0.166 * (amps - ampsAtRead)));
        } else if (VREAD <= 0 || t >= nextVread) { rvolts = volts; nextVread = t + VREAD; }
        if (MODEL_CONTROL) model.applyGains();
        pid.setCoefficients(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF, SHOOTER_KS);
        if (PDELAY) power = pending;
        double p = burst.update(t, true, target, meas, power, rvolts, model, feeding, held);
        if (!Double.isNaN(planned) && Double.isNaN(p)) pid.reset();
        planned = p;
        pid.setOutputRange(0, rvolts / 12.0);
        pending = !Double.isNaN(p) ? Math.max(0, Math.min(1, p))
                : Math.max(0, Math.min(1, pid.calculate(target, meas) * 12.0 / rvolts));
        if (!PDELAY) power = pending;
        hold(feeding);
        if (log != null) log.log(t, stage, power, rvolts, meas, target, feeding, burst.getLogBurst(), burst.getNextBall(),
                burst.getLastExit(), burst.getCurrentAim(), burst.isDisturbed(t), burst.getLastHitGapMs(), feeding && supplyOn ? 1 : 0);
    }

    // --- -Dwait=1: how steady the flywheel waits at the start speed, and how far from its aim each pollen leaves (24 Dec 2026)
    static double hAt = -1, hAim0, hPeak, hPeakTrue, hPrevP; static boolean hOn = false, hCold = false, hCounts = false;
    static final List<Double> hErr = new ArrayList<>(), hTrue = new ArrayList<>(), hAim = new ArrayList<>(), hOver = new ArrayList<>(), hOverTrue = new ArrayList<>(), hAimMove = new ArrayList<>(), hArrive = new ArrayList<>();
    static double hStart, hTime = 0, hAimMin; static int hSwitch = 0;
    static void hold(boolean feeding) {
        double aim = burst.getCurrentAim();
        if (feeding || Double.isNaN(aim)) { hOn = false; return; }
        if (meas < 300) hCold = true;
        if (!hOn || meas < 300) { hOn = true; hAt = -1; hPeak = 0; hStart = t; }
        if (hAt < 0 && meas >= aim - 30) { hAt = t; hAim0 = aim; hAimMin = aim; hPeak = hPeakTrue = 0; if (hCold) hArrive.add(t - hStart); hCounts = hCold; hCold = false; }
        if (hAt < 0 || !hCounts) return;
        if (t < hAt + 0.35) { hPeak = Math.max(hPeak, meas); hPeakTrue = Math.max(hPeakTrue, rpm); hAimMin = Math.min(hAimMin, aim); }
        else if (hPeak > 0) { hOver.add(hPeak - hAim0); hOverTrue.add(hPeakTrue - hAim0); hAimMove.add(hAimMin - hAim0); hPeak = 0; }
        if (t > hAt + 0.5) {
            hErr.add(meas - aim); hTrue.add(rpm - aim); hAim.add(aim);
            if ((power >= .99) != (hPrevP >= .99)) hSwitch++;
            hTime += LOOP;
        }
        hPrevP = power;
    }
    static double pc(List<Double> l, double q) { if (l.isEmpty()) return Double.NaN; List<Double> m = new ArrayList<>(l); java.util.Collections.sort(m); return m.get((int) Math.min(m.size() - 1, q * m.size())); }
    static double sd(List<Double> l) { double m = 0, v = 0; for (double x : l) m += x / l.size(); for (double x : l) v += (x - m) * (x - m) / l.size(); return Math.sqrt(v); }
    static void holdReport() {
        System.out.printf(Locale.US, "OFF AIM true %+.0f %+.0f %+.0f %+.0f (10-90%% %+.0f..%+.0f %+.0f..%+.0f %+.0f..%+.0f %+.0f..%+.0f) seen %+.0f %+.0f %+.0f %+.0f%n", pc(offT.get(0), .5), pc(offT.get(1), .5), pc(offT.get(2), .5), pc(offT.get(3), .5),
                pc(offT.get(0), .1), pc(offT.get(0), .9), pc(offT.get(1), .1), pc(offT.get(1), .9), pc(offT.get(2), .1), pc(offT.get(2), .9), pc(offT.get(3), .1), pc(offT.get(3), .9),
                pc(offS.get(0), .5), pc(offS.get(1), .5), pc(offS.get(2), .5), pc(offS.get(3), .5));
        System.out.printf(Locale.US, "WAIT arrive %.3f s | over seen %+.0f (90%% %+.0f) true %+.0f (90%% %+.0f) aim moved %+.0f | hold seen sd %.0f %+.0f..%+.0f true sd %.1f %+.0f..%+.0f | switches %.1f/s | aim sd %.1f%n",
                pc(hArrive, .5), pc(hOver, .5), pc(hOver, .9), pc(hOverTrue, .5), pc(hOverTrue, .9), pc(hAimMove, .5), sd(hErr), pc(hErr, .05), pc(hErr, .95), sd(hTrue), pc(hTrue, .05), pc(hTrue, .95), hSwitch / Math.max(.001, hTime), sd(hAim));
    }

    static double g() { return rnd.nextGaussian(); }
    static double[] trueExit = new double[4], measExit = new double[4], arrT = new double[4], detT = new double[4];
    static double[] sumDet = new double[4]; static int[] nDet = new int[4];
    // detected timing (what the robot log shows): start->hit1, hit1->hit2, hit1->hit3, hit3->hit4; and seen speeds
    static final List<double[]> detRows = new ArrayList<>();
    static double feedStartT, dbgNeed3, dbgCommit3;
    // -Dc3=, -Dc4=, -Dtravel=: supply running after pollen 1 that commits pollen 3 / 4, then travel time
    static double vmin, eachHeld, lastHeld, prog19, stand1;
    static final double[] need19 = new double[4];
    static boolean tightNow, lateNow, supplyOn;
    static int burstNo = 0;

    static void runBurst() {
        double e;
        if (!AUTO.isEmpty()) {           // a new Auto run: from rest, trigger held from the start
            rpm = 0; meas = 0; hist.clear(); power = pending = 0; planned = Double.NaN; pid.reset();
            burst = newBurst();
            e = t;
        } else if (COLD) {               // shooter was off: from rest, A, then the trigger
            rpm = 0; meas = 0; hist.clear(); power = pending = 0;
            e = t + Math.max(0.8, Math.min(2.6, 1.55 + 0.4 * g()));
        } else e = t + 2.0;
        while (t < e) loop(false, false, "TELEOP");
        double t0 = t;
        while (!burst.startReady(t - t0) && t < t0 + 5) loop(false, true, "TELEOP");
        double feedStart = t;
        feedStartT = t;
        Arrays.fill(measExit, Double.NaN);
        Arrays.fill(arrT, Double.NaN);
        Arrays.fill(restartT, Double.NaN);
        Arrays.fill(detT, Double.NaN);
        // supply at full power: pollen move volts/12 x as fast as at the old constant 12 V speed
        double vf = d("fullsupply", 1) > 0 ? Math.max(1.0, volts / 12.0) : 1.0;
        double first = (F0 + FS * Math.abs(g()) + (rnd.nextDouble() < 0.05 ? 0.15 + 0.30 * rnd.nextDouble() : 0)) / vf;
        double g2 = Math.max(0.055, G2M + G2S * g()) / vf;
        double need3 = C3 + 0.008 * g(), need4 = C4 + 0.012 * g();
        // tight: pollen 3 pressed against pollen 2, arrives 50 +- 10 ms after it (17 Dec logs)
        boolean tight = rnd.nextDouble() < TIGHT && !B19;
        tightNow = tight;
        double tightGap = 0.05 + 0.01 * g();
        if (tight) { need3 = 0.0; need4 = (C4 - C3) + 0.012 * g(); }
        double u1 = rnd2.nextDouble(), u2 = rnd2.nextDouble(), u3 = rnd2.nextDouble(), u4 = rnd2.nextDouble(), u5 = rnd2.nextDouble(), u6 = rnd2.nextDouble();
        if (!tight && u5 < TAIL3) { double x = 0.020 + 0.030 * u6; need3 += x; need4 += x; }
        double travel3 = (TRAVEL + (u1 < LATE3 ? 0.05 + 0.13 * u2 : 0)) / vf, travel4 = (TRAVEL + (u3 < LATE4 ? 0.05 + 0.10 * u4 : 0)) / vf;
        lateNow = u1 < LATE3 || u3 < LATE4 || (!tight && u5 < TAIL3);
        double prog = 0, lag = 0, commit3 = Double.NaN, commit4 = Double.NaN;   // supply running since pollen 1
        prog19 = stand1 = 0;
        double[] noise19 = new double[4], needLine = new double[4];
        double lineAt = lineMoved;
        if (LINE != null) for (int k = 0; k < 4; k++) needLine[k] = Math.max(0.02, LINE[k] + (k == 0 ? d("line1s", G19S) : G19S) * g());   // -Dline1s: pollen 1's own spread
        for (int k = 1; k < 4; k++) need19[k] = Math.max(0.03, (G19RUN != null ? G19RUN[Math.min(k - 1, G19RUN.length - 1)] : G19[Math.min(k - 1, G19.length - 1)]) + (noise19[k] = G19S * g()))
                + (k == 2 && u1 < LATE3 ? 0.05 + 0.13 * u2 : 0) + (k == 3 && u3 < LATE4 ? 0.05 + 0.10 * u4 : 0);
        // -Dp2hold=C2: what-if pollen 2 can be held: it is committed after C2 s of supply running
        // after pollen 1's hit (instead of always 82 ms behind pollen 1)
        double C2 = d("p2hold", -1), prog2 = 0, commit2 = Double.NaN;
        boolean wasStopped = false, wasHold = false;
        Arrays.fill(stopCost, false);
        double holdStart = -1;
        int next = 0, seen = 0;
        vmin = 99; eachHeld = 0; lastHeld = 0;
        push.reset();
        hangs = rndHang.nextDouble() < HANG ? 0.03 + 0.17 * rndHang.nextDouble() : 0;
        double end = Double.NaN, feedT = t, ran1 = 0;
        while (Double.isNaN(end) || t < end) {
            // TeleOp order (FeedControl): the planned wait, else feed
            if (next < 4 && !Double.isNaN(burst.getCurrentAim())) for (int k = next; k < 4; k++) if (burst.getNextBall() <= k) aimNow[k] = burst.getCurrentAim();
            boolean hold = burst.holdSupply();          // per-pollen control (FeedControl's order)
            if (hold && !wasHold) {
                holdStart = t;
                if (next >= 1 && next <= 3 && !Double.isNaN(arrT[next - 1])) touchStop.add(t - arrT[next - 1]);
            }
            if (!hold && wasHold && next >= 1 && next <= 3) {
                restartT[next] = t;
                // feed model B: the first restart before pollen `next` costs extra running (the stack settled back while it stood)
                if (G19RUN != null && B19 && !stopCost[next]) {
                    stopCost[next] = true;
                    need19[next] += Math.max(0, G19[Math.min(next - 1, G19.length - 1)] - G19RUN[Math.min(next - 1, G19RUN.length - 1)]);
                }
            }
            wasHold = hold;
            // the stack still moving just after the stop (coast, and the old one-loop delay)
            boolean coasting = hold && t - holdStart < COAST + (FC_SAME ? 0 : FC_DELAY);
            supplyOn = !hold;
            pushing = push.update(t, supplyOn, burst.getNextBall());
            double dt = LOOP > 0 ? t - feedT : 0.0036;
            feedT = t;
            if (hold) {
                wasStopped = true;
                if (next >= 1 && next <= 2) eachHeld += dt;
                if (next == 3) lastHeld += dt;
            } else {
                if (wasStopped) { lag = LAG; wasStopped = false; }
                if (lag > 0) lag -= dt;
                else if (next >= 1) { double f = vf; prog += dt * f; prog2 += dt * f; }
            }
            if (C2 >= 0 && next >= 1 && Double.isNaN(commit2) && prog2 >= C2) commit2 = t;
            if (Double.isNaN(commit3) && prog >= need3) { commit3 = t; dbgCommit3 = t; dbgNeed3 = need3; }
            if (Double.isNaN(commit4) && prog >= need4) commit4 = t;
            boolean due = false;
            if (LINE != null) {
                if (next == 0 && hold) stand1 += dt;
                due = next < 4 && lineMoved - lineAt >= needLine[next] && (next < 3 || hangs <= 0);
            }
            else if (B19) {
                if (next >= 1 && ((!hold && lag <= 0) || coasting)) prog19 += (coasting ? Math.min(dt, COAST) : dt) * vf;
                if (next == 0 && !hold && lag <= 0) ran1 += dt;
                if (next == 0 && hold) stand1 += dt;
                if (next == 0 && (GATE ? ran1 >= first : t >= feedStart + first)) due = true;
                else if (next >= 1 && next < 4 && prog19 >= need19[next] && (next < 3 || hangs <= 0)) due = true;
            }
            else if (next == 0 && t >= feedStart + first) due = true;
            else if (next == 1 && C2 < 0 && t >= arrT[0] + g2) due = true;
            else if (next == 1 && C2 >= 0 && !Double.isNaN(commit2) && t >= commit2 + Math.max(0.03, g2 - C2)) due = true;
            else if (next == 2 && tight && t >= arrT[1] + tightGap) due = true;
            else if (next == 2 && !tight && !Double.isNaN(commit3) && t >= commit3 + travel3) due = true;
            else if (next == 3 && !Double.isNaN(commit4) && t >= commit4 + travel4 && t >= arrT[2] + 0.05) due = true;
            if (due) {
                if (next >= 1) {                         // came in during a hold / before the last hit was seen
                    nNext++;
                    if (hold) slipHold++;
                    else if (burst.getNextBall() < next) slipRun++;
                }
                if (B19) { prog19 = 0; stackAt[next] = !hold; vfAt[next] = vf; }
                lineAt = lineMoved;
                arrT[next] = t;
                offT.get(next).add(rpm - aimNow[next]); trueExit[next] = rpm; voltAt[next] = VOC - 0.18;
                if (next >= 1 && !Double.isNaN(restartT[next])) travelK.get(next).add(t - restartT[next]);
                double dd = DROP * wear() * DROPK[next] * (1 - DROPS + 2 * DROPS * rnd.nextDouble()) / INERTIA;
                contactLeft = dd; contactRate = dd / CONTACT;
                next++;
                if (next == 4) { end = t + 0.25; rtToLast += t - t0; nRt++; rtList.add(t - t0); }
            }
            if (t > feedStart + 3) end = t;       // safety
            if (burstNo == (int) d("trace", -1) && (LOOP > 0 || ((int) Math.round(1000 * (t - feedStart))) % 10 < 4))
                System.out.printf(Locale.US, "    t %4.0f hold %s prog %3.0f lag %2.0f next %d hits %d meas %4.0f true %4.0f commit3 %s%n",
                        1000 * (t - feedStart), hold ? "Y" : "-", 1000 * prog, 1000 * Math.max(0, lag), next, burst.getNextBall(), meas, rpm,
                        Double.isNaN(commit3) ? "-" : String.format(Locale.US, "%.0f", 1000 * (commit3 - feedStart)));
            loop(true, true, "TELEOP");
            vmin = Math.min(vmin, volts);
            int h = burst.getNextBall();
            if (h > seen && h <= 4) { measExit[h - 1] = burst.getLastExit(); offS.get(h - 1).add(measExit[h - 1] - aimNow[h - 1]); detT[h - 1] = t; seen = h; }
        }
        pushing = 0;
        e = t + 0.3;
        while (t < e) loop(false, false, "TELEOP");
        for (int k = 0; k < 4; k++) if (!Double.isNaN(detT[k]) && !Double.isNaN(arrT[k])) { sumDet[k] += detT[k] - arrT[k]; nDet[k]++; }
        boolean all = true; for (int k = 0; k < 4; k++) all &= !Double.isNaN(detT[k]);
        if (all && System.getProperty("debug") != null && detT[2] - detT[0] < 0.16)
            System.out.printf(Locale.US, "EARLY p3: contact %.0f %.0f %.0f %.0f | detected %.0f %.0f %.0f %.0f ms after start | need3 %.0f commit3 %.0f%n",
                    1000 * (arrT[0] - feedStartT), 1000 * (arrT[1] - feedStartT), 1000 * (arrT[2] - feedStartT), 1000 * (arrT[3] - feedStartT),
                    1000 * (detT[0] - feedStartT), 1000 * (detT[1] - feedStartT), 1000 * (detT[2] - feedStartT), 1000 * (detT[3] - feedStartT),
                    1000 * dbgNeed3, 1000 * (dbgCommit3 - feedStartT));
        if (all) detRows.add(new double[]{detT[0] - feedStartT, detT[1] - detT[0], detT[2] - detT[0], detT[3] - detT[2],
                measExit[0], measExit[1], measExit[2], measExit[3]});
    }

    // -Dcollide=s: pollen 4 > 150 rpm faster than pollen 3 knocks it LOW only when it follows within s
    static final double COLLIDE_S = d("collide", 99);

    // -Drange=, -Dbearing=, -Dshoterr=: a burst from somewhere else than the wall (NaN: today's burst)
    static final double RANGE = d("range", Double.NaN), BEARING = d("bearing", 0);
    static double farther = 0;
    // -Dspotlo=, -Dspothi= (with -Drange, instead of -Dshoterr): how far the window's low and high edge really are from the
    // wall's there (shot_presets.cjs prints both)
    static final double SPOT_LO = d("spotlo", 0), SPOT_HI = d("spothi", 0);
    static BurstController newBurst() {
        if (System.getProperty("forget") != null) AutoAdjust.forget();   // -Dforget=1: every new run starts from the normal numbers
        BurstController b = new BurstController();
        if (Double.isNaN(RANGE)) return b;
        b.setSpot(RANGE, BEARING);
        farther = new org.firstinspires.ftc.teamcode.subsystems.DistanceSpeed().rpm(RANGE, BEARING) + d("shoterr", 0);
        if (System.getProperty("spotlo") != null) farther = 0;
        return b;
    }

    static final double FALLBACK = d("fallback", 0);
    static BallReport.Status[] land() {
        BallReport.Status[] st = new BallReport.Status[4];
        for (int k = 0; k < 4; k++) {
            double base = LAND_TRUE ? trueExit[k] + BIAS[k] : !Double.isNaN(measExit[k]) ? measExit[k] : trueExit[k];
            double x = base - farther + VPUSH * (voltAt[k] - 12.4) + (B19 && stackAt[k] ? STACK * vfAt[k] : 0) + SHIFT[k] + SIGMA * g();
            st[k] = x < LO + SPOT_LO ? BallReport.Status.LOW : x > HI + SPOT_HI ? BallReport.Status.HIGH : BallReport.Status.IN;
            // -Dfallback=share: that many of the pollen up to 225 rpm too fast hit the cell's top edge and drop in front of it: LOW
            if (FALLBACK > 0 && st[k] == BallReport.Status.HIGH && x < HI + SPOT_HI + 225 && rnd3.nextDouble() < FALLBACK) st[k] = BallReport.Status.LOW;
            if (rnd3.nextDouble() < RANDOM) {                                // lands at random (19 Dec fit)
                double u = rnd3.nextDouble();
                st[k] = u < 1 / 3.0 ? BallReport.Status.LOW : u < 2 / 3.0 ? BallReport.Status.IN : BallReport.Status.HIGH;
            }
            if (Double.isNaN(arrT[k])) st[k] = BallReport.Status.MISS;      // never reached the flywheel
        }
        if (trueExit[3] - trueExit[2] > 150 && arrT[3] - arrT[2] < COLLIDE_S) st[2] = BallReport.Status.LOW;   // collision in the air
        return st;
    }

    public static void main(String[] a) throws Exception {
        String mode = a[0];
        int bursts = Integer.parseInt(a[1]);
        rnd = new Random(Long.parseLong(a[2]));
        rnd2 = new Random(1000 + Long.parseLong(a[2]));
        rndHang = new Random(9000 + Long.parseLong(a[2]));
        // -Dfirst=s: when the robot expects pollen 1 (POLLEN_TRAVEL_S[0])  -Dfirstearly=s (POLLEN_FIRST_EARLY_S)
        POLLEN_TRAVEL_S[0] = d("first", POLLEN_TRAVEL_S[0]);
        POLLEN_FIRST_EARLY_S = d("firstearly", POLLEN_FIRST_EARLY_S);
        INTAKE_PUSH_POWER = d("pushpower", INTAKE_PUSH_POWER);
        INTAKE_PUSH_S = d("push", INTAKE_PUSH_S);
        INTAKE_PUSH_AGAIN_S = d("again", INTAKE_PUSH_AGAIN_S);
        VOC = Double.parseDouble(a[3]);
        BurstController.simClock = () -> t;
        ShooterGainStore.persist = false;
        // Robot state as saved on the hub: backup v17dec-learned, or with -Dplant=today the 18 Dec
        // calibration (the robot's model then matches the true flywheel)
        MODEL_A = 14797.81; MODEL_B = 3047.357; MODEL_C = 5.0649;
        BURST_GAP_S = 0.1725; BURST_START_BOOST_RPM = 400;
        if (TODAY) { MODEL_A = PAG / d("weak", 1); MODEL_B = PBG; MODEL_C = PC; BURST_GAP_S = P19 ? 0.11585 : 0.1566; }
        // -Drobotmodel=dec17|today: the robot's saved model differs from the true flywheel (stale file)
        String rm = System.getProperty("robotmodel", "");
        if (rm.equals("dec17")) { MODEL_A = 14797.81; MODEL_B = 3047.357; MODEL_C = 5.0649; }
        if (rm.equals("today")) { MODEL_A = PAG / d("weak", 1); MODEL_B = PBG; MODEL_C = PC; }
        // -Drobotmodel=A,B,C: the robot's saved model (33541_shooter_pidf.txt modelA / modelB / modelC)
        if (rm.contains(",")) { String[] q = rm.split(","); MODEL_A = Double.parseDouble(q[0]); MODEL_B = Double.parseDouble(q[1]); MODEL_C = Double.parseDouble(q[2]); }
        MODEL_A /= INERTIA; MODEL_B /= INERTIA; MODEL_C /= INERTIA;
        // -Ddetscale=x (21 Dec): the hit thresholds times x. A heavier flywheel dips less per pollen, so
        // the robot's thresholds would be scaled with it (default 1 / inertia); -Ddetscale=1 keeps them.
        double ds = d("detscale", 1 / INERTIA);
        SHOT_ON_RPM *= ds; SHOT_OFF_RPM *= ds; SHOT_MIN_FALL_RPM *= ds; SHOT_POLLEN_RPM *= ds; SHOT_NEXT_RPM *= ds; SHOT_TOUCH_ON_RPM *= ds; SHOT_TOUCH_FALL_RPM *= ds;
        SHOOTER_NEAR_RPM = d("target", 5000);
        BURST_PER_POLLEN = d("perpollen", 1) > 0;          // -Dperpollen=0: the 18 Dec nonstop burst
        POLLEN_EARLY_STOP = d("early", POLLEN_EARLY_STOP ? 1 : 0) > 0;   // -Dearly=0: stop only on the sure hit
        POLLEN_TOL_RPM = d("tol", POLLEN_TOL_RPM);
        BATTERY_START_RPM_PER_V = d("battrim", BATTERY_START_RPM_PER_V);   // -Dbattrim=0: no high-battery trim
        SHOT_WINDOW_BUILD = System.getProperty("wbuild", SHOT_WINDOW_BUILD);   // -Dwbuild=dec19b: fresh window
        String tr = System.getProperty("trims");           // -Dtrims=a,b,c,d (per-pollen trims)
        if (tr != null) { String[] q = tr.split(","); for (int k = 0; k < 4; k++) POLLEN_TRIM_RPM[k] = Double.parseDouble(q[k]); }
        // -Dset=NAME=value;NAME=value,value,...: any number of RobotConstants
        for (String s : System.getProperty("set", "").split(";")) if (s.contains("=")) {
            java.lang.reflect.Field f = org.firstinspires.ftc.teamcode.RobotConstants.class.getField(s.substring(0, s.indexOf('=')));
            String v = s.substring(s.indexOf('=') + 1);
            if (f.getType() == boolean.class) f.setBoolean(null, v.equals("1") || v.equals("true"));
            else if (f.getType() == double[].class) f.set(null, Arrays.stream(v.split(",")).mapToDouble(Double::parseDouble).toArray());
            else f.setDouble(null, Double.parseDouble(v));
        }
        MODEL_CONTROL = true;
        // -Dhead1=rpm: BURST_START_HEADROOM_RPM (pollen 1 at most this far below full power)
        BURST_START_HEADROOM_RPM = d("head1", BURST_START_HEADROOM_RPM);
        SHOOTER_WAIT_AT_START = d("waitstart", 1) > 0;   // -Dwaitstart=0: hold the A speed until the trigger
        target = SHOOTER_NEAR_RPM;

        model = new FlywheelModel();
        model.applyGains();
        // -Dwindow=file: start from a saved scoring window (e.g. backups/v17dec-learned/33541_shooter_window.txt)
        if (System.getProperty("window") != null) ShotWindow.simLoadFile = new File(System.getProperty("window"));
        burst = newBurst();
        if (mode.equals("win")) {                 // print what a saved window plans, then stop
            ShotWindow w = new ShotWindow();
            w.load();
            for (double reach : new double[]{4500, 4600, 4700, 4800, 4900, 5100}) {
                ShotWindow.Plan pl = w.plan("A", reach);
                System.out.printf(Locale.US, "reach %4.0f: lo %.0f hi %.0f shifts %+.0f %+.0f %+.0f %+.0f off1 %.0f | aims %.0f %.0f %.0f %.0f chance %.2f %.2f %.2f %.2f%n",
                        reach, w.lo("A"), w.hi("A"), w.shift("A", 0), w.shift("A", 1), w.shift("A", 2), w.shift("A", 3), w.offset(1),
                        pl.speeds[0], pl.speeds[1], pl.speeds[2], pl.speeds[3], pl.chance[0], pl.chance[1], pl.chance[2], pl.chance[3]);
            }
            return;
        }
        pid = new PIDFController(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF, SHOOTER_KS);
        pid.setOutputRange(0, 1);
        pid.setIntegralLimit(0.15);
        pid.setDerivativeFilter(0.8);
        if (a.length > 4) { log = new ShooterLog(new File(a[4])); pollenLog = new PollenLog(new File(a[4])); burst.setPollenLog(pollenLog); }
        while (t < 3) loop(false, false, "TELEOP");

        int[] inByPos = new int[4];
        int all4 = 0, all4Late = 0; int[] lowBy = new int[4], highBy = new int[4];
        int totalIn = 0, lateIn = 0, nLate = 0, full = 0, coll = 0, unsureN = 0;
        double[] seenOff = new double[4]; int nOff = 0;
        double[] gaps = new double[4];
        List<String> lines = new ArrayList<>();
        for (int b = 0; b < bursts; b++) {
            burstNo = b + 1;
            if (b == bursts / 2 && System.getProperty("then") != null) {   // -Dthen=range,bearing,shoterr: the second half from there
                double[] q = Arrays.stream(System.getProperty("then").split(",")).mapToDouble(Double::parseDouble).toArray();
                burst.setSpot(q[0], q[1]);
                farther = new org.firstinspires.ftc.teamcode.subsystems.DistanceSpeed().rpm(q[0], q[1]) + q[2];
            }
            runBurst();
            double bs = burst.getLastBurstS();
            if (!Double.isNaN(bs) && burst.getLastBurstInfo().endsWith("4")) { sumBurstS += bs; nBurstS++; }
            BallReport.Status[] st = land();
            double[] wms = burst.getLastWaitMs();
            for (int k = 0; k < 4; k++) if (!Double.isNaN(wms[k])) { sumWaitK[k] += wms[k]; nWaitK[k]++; }
            if (trueExit[3] - trueExit[2] > 150 && arrT[3] - arrT[2] < COLLIDE_S) coll++;
            int in = 0;
            for (int k = 0; k < 4; k++) if (st[k] == BallReport.Status.IN) { in++; inByPos[k]++; }
            for (int k = 0; k < 4; k++) { if (st[k] == BallReport.Status.LOW) lowBy[k]++; if (st[k] == BallReport.Status.HIGH) highBy[k]++; }
            if (ROW) {                      // one short line per burst for the scripts: burst, IN, counted, ms, true speed - aim, AutoAdjust, seen speed - aim
                double[] am = burst.getAims();
                StringBuilder q = new StringBuilder(String.format(Locale.US, "ROW %d %d %d %.0f", b + 1, in, burst.getNextBall(), 1000 * (rtList.isEmpty() ? 0 : rtList.get(rtList.size() - 1))));
                for (int k = 0; k < 4; k++) q.append(String.format(Locale.US, " %.0f", trueExit[k] - am[k]));
                AutoAdjust ad = burst.getAdjust();
                q.append(String.format(Locale.US, " %.0f %.3f %.0f %.0f %.0f", ad.getTakes(), ad.getStrength(), ad.getExtra(1), ad.getExtra(2), ad.getExtra(3)));
                for (int k = 0; k < 4; k++) q.append(String.format(Locale.US, " %.0f", measExit[k] - am[k]));
                q.append(String.format(Locale.US, " %.0f", 1000 * stand1));      // supply standing before pollen 1
                System.out.println(q);
            }
            totalIn += in;
            if (in == 4) { all4++; if (b >= bursts / 2) all4Late++; }
            if (b >= bursts / 2) { lateIn += in; nLate++; }
            boolean all = true;
            for (int k = 0; k < 4; k++) all &= !Double.isNaN(measExit[k]);
            if (all) { full++; nOff++; for (int k = 1; k < 4; k++) seenOff[k] += measExit[0] - measExit[k]; }
            for (int k = 1; k < 4; k++) gaps[k] += arrT[k] - arrT[k - 1];
            sumDur += arrT[3] - arrT[0];
            if (all) { nSeenTrue++; for (int k = 0; k < 4; k++) sumSeenTrue[k] += measExit[k] - trueExit[k]; }
            if (b >= bursts / 2) { nTrue++; for (int k = 0; k < 4; k++) { sumTrue[k] += trueExit[k]; sumTrue2[k] += trueExit[k] * trueExit[k]; } }
            String counted = burst.getLastAction().replaceAll(" - report.*", "");
            if (counted.contains("count unsure")) unsureN++;
            if (mode.equals("learn")) burst.applyReport(st);
            if (mode.equals("calib") || System.getProperty("all") != null || (b < 3 || b % 10 == 9))
                lines.add(String.format(Locale.US, "  burst %2d: aims %4.0f %4.0f %4.0f seen %4.0f %4.0f %4.0f %4.0f  true %4.0f %4.0f %4.0f %4.0f  gaps %3.0f %3.0f %3.0f ms  %s/%s/%s/%s  V %.2f | %s",
                        b + 1, burst.getAims()[0], burst.getAims()[2], burst.getAims()[3],
                        measExit[0], measExit[1], measExit[2], measExit[3], trueExit[0], trueExit[1], trueExit[2], trueExit[3],
                        1000 * (arrT[1] - arrT[0]), 1000 * (arrT[2] - arrT[1]), 1000 * (arrT[3] - arrT[2]),
                        st[0].label, st[1].label, st[2].label, st[3].label, vmin,
                        System.getProperty("all") != null ? (tightNow ? " TIGHT" : "") + (lateNow ? " LATE" : "") + " [" + counted + "]"
                                + String.format(Locale.US, " | contact %.0f %.0f %.0f %.0f detected %.0f %.0f %.0f %.0f ms after supply start",
                                    1000 * (arrT[0] - feedStartT), 1000 * (arrT[1] - feedStartT), 1000 * (arrT[2] - feedStartT), 1000 * (arrT[3] - feedStartT),
                                    1000 * (detT[0] - feedStartT), 1000 * (detT[1] - feedStartT), 1000 * (detT[2] - feedStartT), 1000 * (detT[3] - feedStartT))
                                : burst.getLastAction()));
        }
        if (!System.getProperty("quiet", "").equals("1")) for (String l : lines) System.out.println(l);
        if (System.getProperty("wait") != null) holdReport();
        System.out.printf(Locale.US, "%s VOC %.2f dropx %.2f win %+.0f: %.2f IN/burst (last half %.2f) | p1-4 IN %.0f%% %.0f%% %.0f%% %.0f%% | seen below p1 %.0f %.0f %.0f | gaps %.0f %.0f %.0f ms | collisions %d%n",
                mode, VOC, DROPX, d("win", 0), (double) totalIn / bursts, (double) lateIn / Math.max(1, nLate),
                100.0 * inByPos[0] / bursts, 100.0 * inByPos[1] / bursts, 100.0 * inByPos[2] / bursts, 100.0 * inByPos[3] / bursts,
                seenOff[1] / Math.max(1, nOff), seenOff[2] / Math.max(1, nOff), seenOff[3] / Math.max(1, nOff),
                1000 * gaps[1] / bursts, 1000 * gaps[2] / bursts, 1000 * gaps[3] / bursts,
                coll);
        System.out.printf(Locale.US, "   4of4 %.0f%% (last half %.0f%%) | LOW %d %d %d %d HIGH %d %d %d %d | count unsure %d of %d bursts%n", 100.0 * all4 / bursts, 100.0 * all4Late / Math.max(1, nLate),
                lowBy[0], lowBy[1], lowBy[2], lowBy[3], highBy[0], highBy[1], highBy[2], highBy[3], unsureN, bursts);
        System.out.printf(Locale.US, "   pollen 1->4 %.0f ms | seen-true %.0f %.0f %.0f %.0f%n", 1000 * sumDur / bursts,
                sumSeenTrue[0] / Math.max(1, nSeenTrue), sumSeenTrue[1] / Math.max(1, nSeenTrue),
                sumSeenTrue[2] / Math.max(1, nSeenTrue), sumSeenTrue[3] / Math.max(1, nSeenTrue));
        double[] m = new double[4], sd = new double[4];
        for (int k = 0; k < 4; k++) { m[k] = sumTrue[k] / Math.max(1, nTrue); sd[k] = Math.sqrt(Math.max(0, sumTrue2[k] / Math.max(1, nTrue) - m[k] * m[k])); }
        System.out.printf(Locale.US, "   true speed at contact (last half) %.0f+-%.0f %.0f+-%.0f %.0f+-%.0f %.0f+-%.0f | trigger -> pollen 4 %.0f ms%n",
                m[0], sd[0], m[1], sd[1], m[2], sd[2], m[3], sd[3], 1000 * rtToLast / Math.max(1, nRt));
        List<Double> rs = new ArrayList<>(rtList); Collections.sort(rs);
        int out04 = 0; for (double r : rs) if (r + CONTACT <= 0.4) out04++;
        System.out.printf(Locale.US, "   BURST TIME trigger -> pollen 4 contact: median %.0f p90 %.0f max %.0f ms | pollen 4 out (+%.0f ms) within 0.4 s: %d of %d"
                        + " | robot sees pollen 4 at %.0f ms (%d bursts)%n",
                rs.isEmpty() ? 0 : 1000 * rs.get(rs.size() / 2), rs.isEmpty() ? 0 : 1000 * rs.get((int) (0.9 * (rs.size() - 1))),
                rs.isEmpty() ? 0 : 1000 * rs.get(rs.size() - 1), 1000 * CONTACT, out04, bursts,
                1000 * sumBurstS / Math.max(1, nBurstS), nBurstS);
        if (!detRows.isEmpty()) {
            String[] nm = {"start->hit1", "hit1->hit2", "hit1->hit3", "hit3->hit4", "seen p1", "seen p2", "seen p3", "seen p4"};
            StringBuilder sb = new StringBuilder("   DETECTED (all bursts):");
            for (int j = 0; j < 8; j++) {
                double mm = 0, ss = 0; for (double[] r : detRows) mm += r[j]; mm /= detRows.size();
                for (double[] r : detRows) ss += (r[j] - mm) * (r[j] - mm); ss = Math.sqrt(ss / detRows.size());
                double sc = j < 4 ? 1000 : 1;
                sb.append(String.format(Locale.US, " %s %.0f+-%.0f", nm[j], sc * mm, sc * ss));
            }
            int early = 0; for (double[] r : detRows) if (r[2] < 0.16) early++;
            sb.append(String.format(Locale.US, " | pollen 3 within 160 ms of pollen 1: %.0f%%", 100.0 * early / detRows.size()));
            System.out.println(sb);
        }
        List<Double> ts = new ArrayList<>(touchStop); Collections.sort(ts);
        System.out.printf(Locale.US, "   SUPPLY STOP touch -> stop median %.0f ms (10-90%% %.0f-%.0f) | pollen 2-4 in during a hold %d, before the last hit was seen %d, of %d (%.0f%%)"
                        + " | early stops %d of %d, %.0f ms before the hit, no pollen %d%n",
                ts.isEmpty() ? 0 : 1000 * ts.get(ts.size() / 2), ts.isEmpty() ? 0 : 1000 * ts.get(ts.size() / 10),
                ts.isEmpty() ? 0 : 1000 * ts.get(ts.size() * 9 / 10), slipHold, slipRun, nNext, 100.0 * (slipHold + slipRun) / Math.max(1, nNext),
                burst.getEarlyStops(), burst.getEarlyChances(), burst.getAvgEarlyMs(), burst.getEarlyFalse());
        System.out.printf(Locale.US, "   detected after contact %.0f %.0f %.0f %.0f ms%n", 1000 * sumDet[0] / Math.max(1, nDet[0]),
                1000 * sumDet[1] / Math.max(1, nDet[1]), 1000 * sumDet[2] / Math.max(1, nDet[2]), 1000 * sumDet[3] / Math.max(1, nDet[3]));
        System.out.printf(Locale.US, "   supply held before pollen 2/3/4: %.0f / %.0f / %.0f ms (avg) | per-pollen %s | aims last burst %.0f %.0f %.0f %.0f%n",
                sumWaitK[1] / Math.max(1, nWaitK[1]), sumWaitK[2] / Math.max(1, nWaitK[2]), sumWaitK[3] / Math.max(1, nWaitK[3]),
                BurstController.perPollen() ? "ON" : "off", burst.getAims()[0], burst.getAims()[1], burst.getAims()[2], burst.getAims()[3]);
        double[] trv = new double[4];
        for (int k = 1; k <= 3; k++) { List<Double> l = new ArrayList<>(travelK.get(k)); Collections.sort(l); trv[k] = l.isEmpty() ? Double.NaN : 1000 * l.get(l.size() / 2); }
        System.out.printf(Locale.US, "   restart -> contact pollen 2/3/4: median %.0f / %.0f / %.0f ms (held pollen)%n",
                trv[1], trv[2], trv[3]);
        if (log != null) log.close();
        if (pollenLog != null) pollenLog.close();
    }
}
