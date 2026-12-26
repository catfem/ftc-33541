package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.calib.CalibrationStore;
import org.firstinspires.ftc.teamcode.control.DriveAssist;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.web.FieldView;
import org.firstinspires.ftc.teamcode.web.FieldViewWeb;
import org.firstinspires.ftc.teamcode.web.WebDrive;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Drives the robot from a computer: the web page's Drive tab (http://192.168.43.1:8080/33541), with the keyboard or the mouse.
 *
 * HOME / PRACTICE ONLY, NEVER AT AN EVENT: there only the Driver Station may drive a robot, and no computer may be on its Wi-Fi (R704, R901,
 * R904). That is why it is an OpMode of its own: "33541 TeleOp" and "33541 Auto" don't know the page's commands.
 *
 * Only the 4 drive motors and the odometry: shooter, intake, supply, gate and flower arms are not touched.
 * START shows a PIN; the computer needs it. Somebody stays at the robot with the Driver Station: its STOP always stops.
 * Gamepad 1: the sticks drive (the robot's front = forward, left bumper = slow) and win over the computer. B = the computer is out.
 * Everything that stops the robot: web/WebDrive.
 */
@TeleOp(name = WebDrive.OPMODE, group = "33541")
public class ComputerDrive33541 extends LinearOpMode {

    @Override
    public void runOpMode() {
        boolean hold = POSITION_HOLD, field = FIELD_CENTRIC;
        telemetry.setMsTransmissionInterval(100);
        CalibrationStore.load();
        Drivetrain drive = new Drivetrain(hardwareMap);
        Localizer localizer = new Localizer(hardwareMap);
        DriveAssist assist = new DriveAssist();
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
        double volts = battery.getVoltage();
        ElapsedTime sinceVolts = new ElapsedTime(), sinceTold = new ElapsedTime();

        String wrong = !FIELD_VIEW_WEB ? "the web page is off (RobotConstants.FIELD_VIEW_WEB)"
                : !drive.isAvailable() ? drive.getMissing() + " not in the robot configuration" : "";
        String page = "http://192.168.43.1:8080" + FieldViewWeb.PAGE;
        do {                                     // once at least: START may be pressed while the robot still gets ready
            localizer.setStart(FieldView.getStart(), false);
            if (opModeInInit()) localizer.askAgain();
            localizer.update();
            if (sinceTold.seconds() >= 0.25) {
                sinceTold.reset();
                telemetry.addLine("COMPUTER DRIVE: the web page drives the robot.");
                telemetry.addLine("HOME / PRACTICE ONLY. Not allowed at an event (R704, R901).");
                telemetry.addLine();
                if (!wrong.isEmpty()) telemetry.addLine("!! IT CAN'T DRIVE: " + wrong);
                telemetry.addLine("1. Robot on the floor, nobody near. One person stays here: STOP always stops it.");
                telemetry.addLine("2. Computer on the robot's Wi-Fi: " + page + ", tab Drive");
                telemetry.addLine("3. START: this screen shows the PIN for the computer.");
                telemetry.addLine(localizer.describe());
                telemetry.update();
            }
            sleep(20);
        } while (opModeInInit());
        if (isStopRequested() || !wrong.isEmpty()) {
            localizer.stop();
            return;
        }

        try {
            String pin = WebDrive.open(), state = "";
            FieldView.begin(WebDrive.OPMODE);
            // while nobody drives there is no power on the wheels: no counter hit
            POSITION_HOLD = false;
            FIELD_CENTRIC = false;               // "up in the picture" is turned into the robot's directions here
            boolean stopped = true;
            while (opModeIsActive()) {
                sleep(10);
                if (sinceVolts.seconds() >= VOLT_PERIOD_S) {
                    sinceVolts.reset();
                    double v = battery.getVoltage();
                    if (v > 1) volts = v;
                }
                localizer.setDrivePower(drive.getPowerForward(), drive.getPowerLeft(), volts);
                localizer.update();
                drive.setGroundSpeed(localizer.getVx(), localizer.getVy(), localizer.getOmega(), volts, localizer.hasPose() && localizer.isDirectionOk());

                if (gamepad1.b && !gamepad1.start) WebDrive.stop("B on gamepad 1");
                double scale = gamepad1.left_bumper ? DRIVE_SLOW_SCALE : 1;
                double forward = scale * stick(-gamepad1.left_stick_y), right = scale * stick(gamepad1.left_stick_x), turn = scale * stick(gamepad1.right_stick_x);
                boolean pad = forward != 0 || right != 0 || turn != 0, drives = pad;
                if (pad) {
                    WebDrive.padDrives(WebDrive.now());
                } else {
                    WebDrive.Sticks s = WebDrive.read(WebDrive.now());
                    // without the gyro nobody knows which way "up in the picture" is
                    if (s != null && (Double.isNaN(s.up) || localizer.hasHeading())) {
                        double[] way = s.toRobot(localizer.getHeading());
                        forward = way[0];
                        right = way[1];
                        turn = s.turn;
                        drives = true;
                    }
                }
                if (drives) {
                    assist.drive(forward, right, turn, false, null, localizer, drive);
                } else if (!stopped) {
                    drive.stop();
                    assist.reset();
                }
                stopped = !drives;

                state = WebDrive.describe(WebDrive.now());
                localizer.publishView(state);
                assist.publishView(localizer);
                FieldView.setRobot(volts, -1, null);
                if (sinceTold.seconds() < 0.1) continue;
                sinceTold.reset();
                telemetry.addLine("PIN for the computer:  " + pin);
                telemetry.addLine(page + ", tab Drive");
                telemetry.addLine();
                telemetry.addData("Now", state);
                telemetry.addData("Battery", "%.1f V", volts);
                telemetry.addLine(localizer.describe());
                telemetry.addLine();
                telemetry.addLine("STOP here always stops it. GP1 B = the computer is out, GP1 sticks = you drive.");
                telemetry.addLine("Home / practice only, never at an event (R704, R901).");
                telemetry.update();
            }
        } finally {
            WebDrive.close();
            drive.stop();
            localizer.stop();
            FieldView.end();
            POSITION_HOLD = hold;
            FIELD_CENTRIC = field;
        }
    }

    private static double stick(double v) { return Math.abs(v) < STICK_DEADBAND ? 0 : v; }
}
