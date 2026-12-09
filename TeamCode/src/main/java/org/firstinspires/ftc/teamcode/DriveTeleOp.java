package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Main TeleOp for the current BIOBUZZ robot: mecanum drive + intake + Pinpoint odometry.
 *
 * WIRING (robot configuration on the Driver Hub - names are case-sensitive)
 *   Control Hub motors:    0 frontLeft, 1 frontRight, 2 backLeft, 3 backRight
 *   Expansion Hub motors:  0 intake
 *   Control Hub I2C bus 1: pinpoint
 *
 * GAMEPAD 1 - DRIVER (Start + A to assign; PlayStation: Options + Cross)
 *   Left stick          = forward/back and strafe (REVERSED: see DRIVE_REVERSED)
 *   Right stick X       = turn
 *   Hold R2             = slow mode (35%)
 *   Start / Options     = reset the odometry position to (0, 0, 0 deg)
 *
 * GAMEPAD 2 - OPERATOR (Start + B to assign; PlayStation: Options + Circle)
 *   A / Cross           = intake on / off
 *   Hold B / Circle     = intake in reverse (clears jams)
 *
 * First test with the wheels off the ground. If pushing the stick forward makes the robot
 * spin, swap the left/right motor directions in the TUNING SECTION.
 */
@TeleOp(name = "Drive TeleOp", group = "BIOBUZZ")
public class DriveTeleOp extends LinearOpMode {

    // ================= TUNING SECTION =================
    // Motor directions: goBILDA mecanum usually needs the LEFT side reversed.
    private static final DcMotorSimple.Direction LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    // true = stick directions reversed: stick UP drives BACKWARD, stick RIGHT strafes LEFT
    // (the other end of the robot is the front). Turning is unchanged.
    private static final boolean DRIVE_REVERSED = true;
    private static final double STRAFE_DIRECTION = -1.0; // our fix for inverted strafing; +1 if it goes the wrong way
    private static final double TURN_DIRECTION = 1.0;    // -1 if turning goes the wrong way
    private static final double STRAFE_BOOST = 1.15;     // mecanum strafes slower; a small boost evens it out
    private static final double INPUT_GAIN = 1.25;       // our fix for TeleOp feeling slow: full power sooner on the stick
    private static final double SPEED_NORMAL = 1.0;
    private static final double SPEED_SLOW = 0.35;       // hold R2
    private static final double TRIGGER_PRESSED = 0.3;   // how far R2 must be pulled to count
    // ==================================================

    private DcMotor frontLeft, frontRight, backLeft, backRight;

    @Override
    public void runOpMode() {
        RobotUtil.enableBulkCaching(hardwareMap);
        telemetry = PanelsView.joined(telemetry);  // also shows in Panels (192.168.43.1:8001)

        // Drive motors - all on the Control Hub.
        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");   // port 0
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");  // port 1
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");    // port 2
        backRight  = hardwareMap.get(DcMotor.class, "backRight");   // port 3

        frontLeft.setDirection(LEFT_DIRECTION);
        backLeft.setDirection(LEFT_DIRECTION);
        frontRight.setDirection(RIGHT_DIRECTION);
        backRight.setDirection(RIGHT_DIRECTION);

        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            // BRAKE stops the robot quickly when the stick is released.
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            // We set power directly; the encoders still count for Hardware Check / tuning.
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // Intake - Expansion Hub port 0 (see Intake.java).
        Intake intake = new Intake(hardwareMap);

        // Pinpoint - Control Hub I2C bus 1. We don't reset it here, so it keeps the position
        // AUTO ended at. tryGet: the TeleOp still drives if it's unplugged.
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");

        while (opModeInInit()) {
            double volts = RobotUtil.batteryVoltage(hardwareMap);
            telemetry.addData("Status", "Ready - press START");
            telemetry.addData("Battery", "%.2f V%s", volts, volts < RobotUtil.LOW_BATTERY_VOLTS ? "  LOW - SWAP IT" : "");
            telemetry.addData("Pinpoint", pinpoint != null ? "found" : "NOT FOUND - check I2C bus 1, name 'pinpoint'");
            telemetry.addData("Intake", "Expansion Hub port 0 'intake'");
            telemetry.update();
        }

        boolean intakeOn = false;
        boolean lastA = false;
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();

            // ---------------- DRIVE (gamepad 1)
            double drive  = -gamepad1.left_stick_y;  // stick up is negative, so flip it
            double strafe =  gamepad1.left_stick_x * STRAFE_DIRECTION * STRAFE_BOOST;
            if (DRIVE_REVERSED) {  // drive "backwards" from the controller's view
                drive = -drive;
                strafe = -strafe;
            }
            double turn   =  gamepad1.right_stick_x * TURN_DIRECTION;
            boolean slow  = gamepad1.right_trigger > TRIGGER_PRESSED;  // R2
            double speed  = slow ? SPEED_SLOW : SPEED_NORMAL;

            double fl = (drive + strafe + turn) * INPUT_GAIN;
            double bl = (drive - strafe + turn) * INPUT_GAIN;
            double fr = (drive - strafe - turn) * INPUT_GAIN;
            double br = (drive + strafe - turn) * INPUT_GAIN;
            // Scale down together if any wheel would go over 100%, so the robot keeps its direction.
            double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(bl)),
                    Math.max(Math.abs(fr), Math.abs(br))));
            frontLeft.setPower(fl / max * speed);
            backLeft.setPower(bl / max * speed);
            frontRight.setPower(fr / max * speed);
            backRight.setPower(br / max * speed);

            // Odometry reset (Start / Options): call this position (0, 0) facing 0 degrees.
            if (pinpoint != null) {
                if (gamepad1.start) {
                    pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
                }
                pinpoint.update();
            }

            // ---------------- INTAKE (gamepad 2)
            // A toggles on/off (one press = one change); holding B reverses and wins over A.
            if (gamepad2.a && !lastA) intakeOn = !intakeOn;
            lastA = gamepad2.a;
            if (gamepad2.b) {
                intake.reverse();
            } else if (intakeOn) {
                if (!intake.isIntaking()) intake.start();
            } else {
                intake.stop();
            }
            intake.update();

            // ---------------- TELEMETRY
            telemetry.addData("Drive", slow ? "SLOW (35%)" : "normal");
            telemetry.addData("Intake", gamepad2.b ? "REVERSE" : (intakeOn ? "ON" : "off"));
            if (pinpoint != null) {
                telemetry.addData("Odometry x / y / heading", "%.1f in / %.1f in / %.1f deg",
                        pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                        pinpoint.getHeading(AngleUnit.DEGREES));
            } else {
                telemetry.addData("Odometry", "Pinpoint not found");
            }
            telemetry.addData("Loop", "%.0f ms", loopMs);
            telemetry.update();
        }
    }
}
