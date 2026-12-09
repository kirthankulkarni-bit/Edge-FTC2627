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
 * BIOBUZZ TeleOp: everything in Drive TeleOp, plus launcher, Limelight auto-aim, field-centric
 * drive and match alerts. Use it once the launcher and Limelight are on the robot; until then
 * use "Drive TeleOp". Controls that both share are the same in both.
 *
 * DRIVER (gamepad 1)
 *   Left stick            = drive / strafe   (REVERSED: see DRIVE_REVERSED)
 *   Right stick X         = turn
 *   Hold R2               = slow mode (35%)
 *   Start / Options       = reset odometry to (0, 0, 0 deg) - also the field-centric "forward":
 *                           point the robot AWAY from you, then press
 *   Back / Share          = field-centric ON/OFF (needs the Pinpoint)
 *   Left bumper (hold)    = AUTO-AIM (AutoAim): turret tracks our HIVE tag, flywheel + hood set
 *                           for the distance (Launcher.SHOT_TABLE). No turret = turns the robot.
 *
 * OPERATOR (gamepad 2)
 *   A / Cross             = intake on / off (stops by itself at 4 POLLEN if a beam-break is fitted)
 *   Hold B / Circle       = intake in reverse (clears jams)
 *   Y / Triangle          = spin up launcher       X / Square = stop launcher
 *   Right bumper          = launch everything we hold (waits until the flywheel is at speed;
 *                           screen shows READY when auto-aim says turret + flywheel are on target)
 *   Dpad up / down        = fix the POLLEN count
 *   Dpad left / right     = nudge the turret       Back / Share = turret straight ahead
 *
 * RUMBLE ALERTS (both gamepads)
 *   2 blips  = intake full (4 POLLEN)
 *   long     = 60 s left: FLOWER scoring is now allowed (G410)
 *   3 blips  = 15 s left: head to the LOADING ZONE to park
 *
 * BEFORE START: gamepad 1 X = red, B = blue (defaults to the alliance of the last auto run).
 */
@TeleOp(name = "BIOBUZZ TeleOp", group = "BIOBUZZ")
public class BiobuzzTeleOp extends LinearOpMode {

    // ================= TUNING SECTION =================
    // Drive (same feel as Drive TeleOp)
    // true = stick directions reversed: stick UP drives the robot BACKWARD and stick RIGHT strafes
    // LEFT (for driving with the other end of the robot as the front). Turning is unchanged.
    // Only applies in robot-centric mode; field-centric already uses the driver's view.
    private static final boolean DRIVE_REVERSED = true;
    private static final double STRAFE_DIRECTION = -1.0; // our fix for inverted strafing; +1 if it goes the wrong way
    private static final double TURN_DIRECTION = 1.0;
    private static final double INPUT_GAIN = 1.25;  // our fix for TeleOp feeling slow
    private static final double STRAFE_BOOST = 1.15;
    private static final double SPEED_NORMAL = 1.0;
    private static final double SPEED_SLOW = 0.35;       // hold R2
    private static final double TRIGGER_PRESSED = 0.3;
    // Field-centric: +1 if the Pinpoint heading grows when the robot turns LEFT (counter-clockwise).
    // TODO: if field-centric drives the wrong way after turning the robot, set to -1.
    private static final double HEADING_SIGN = 1.0;
    // Auto-aim: turn power per degree of tx, capped so it can't spin wildly
    private static final double AIM_KP = 0.02;          // TODO: tune; flip the sign if it turns away
    private static final double AIM_MAX_TURN = 0.4;
    private static final double CAMERA_TX_OFFSET_DEG = 0; // TODO: same value as in BiobuzzAuto
    // Match timing (TELEOP is 2:00)
    private static final double TELEOP_SECONDS = 120;
    private static final double ENDGAME_LEFT = 60;   // FLOWER scoring opens (G410)
    private static final double PARK_WARNING_LEFT = 15;
    // ==================================================

    private DcMotor frontLeft, backLeft, frontRight, backRight;

    @Override
    public void runOpMode() {
        RobotUtil.enableBulkCaching(hardwareMap);
        telemetry = PanelsView.joined(telemetry);  // telemetry also shows in Panels

        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");   // Control Hub port 0
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");  // port 1
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");    // port 2
        backRight  = hardwareMap.get(DcMotor.class, "backRight");   // port 3

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : new DcMotor[]{frontLeft, backLeft, frontRight, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        Intake intake = new Intake(hardwareMap);
        // AutoAim = Limelight (GoalVision) + Turret + Launcher working together.
        AutoAim autoAim = new AutoAim(hardwareMap);
        Launcher launcher = autoAim.launcher;
        Turret turret = autoAim.turret;  // servo port 0 "turret"
        turret.center();
        // The Pinpoint keeps its heading from AUTO (we don't reset it here), so field-centric
        // works right away if the driver zeroes it once.
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");
        // The auto ends with an empty robot (it launches everything), so start TeleOp at 0.
        intake.setCount(0);

        boolean red = BiobuzzAuto.lastAllianceRed;
        while (opModeInInit()) {
            if (gamepad1.x) red = true;
            if (gamepad1.b) red = false;
            autoAim.setAlliance(red ? GoalVision.Alliance.RED : GoalVision.Alliance.BLUE);
            double volts = RobotUtil.batteryVoltage(hardwareMap);
            telemetry.addData("Alliance (X red / B blue)", red ? "RED" : "BLUE");
            telemetry.addData("Battery", "%.2f V%s", volts, volts < RobotUtil.LOW_BATTERY_VOLTS ? "  LOW - SWAP IT" : "");
            telemetry.addData("Limelight", autoAim.vision.available() ? "found" : "not configured - no auto-aim");
            telemetry.addData("Pinpoint", pinpoint != null ? "found" : "not configured - robot-centric only");
            telemetry.addData("Last auto ended at", RobotUtil.lastAutoPose == null ? "none" : RobotUtil.lastAutoPose.toString());
            telemetry.update();
        }

        boolean lastUp = false, lastDown = false, lastBack = false, lastA = false;
        boolean intakeOn = false;
        boolean firing = false, wasFull = false;
        boolean fieldCentric = false;
        double headingZero = 0;
        boolean endgameAlerted = false, parkAlerted = false;
        double volts = RobotUtil.batteryVoltage(hardwareMap);
        ElapsedTime matchTimer = new ElapsedTime();
        ElapsedTime voltTimer = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();

            // ---------------- DRIVE (gamepad 1)
            double stickFwd   = -gamepad1.left_stick_y;
            double stickRight =  gamepad1.left_stick_x;
            if (DRIVE_REVERSED && !fieldCentric) {  // drive "backwards" from the controller's view
                stickFwd = -stickFwd;
                stickRight = -stickRight;
            }
            double turn       =  gamepad1.right_stick_x * TURN_DIRECTION;

            // Field-centric: "up on the stick" always means "away from the driver",
            // no matter which way the robot faces. Needs the robot's heading.
            if (pinpoint != null) {
                pinpoint.update();
                if (gamepad1.back && !lastBack) fieldCentric = !fieldCentric;
                if (gamepad1.start) {
                    // Reset odometry to (0, 0, 0 deg); that heading becomes field-centric "forward".
                    pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
                    headingZero = 0;
                }
            }
            lastBack = gamepad1.back;
            double drive = stickFwd, right = stickRight;
            if (fieldCentric && pinpoint != null) {
                double h = HEADING_SIGN * (pinpoint.getHeading(AngleUnit.RADIANS) - headingZero);
                // Rotate the stick direction from the field's frame into the robot's frame.
                drive = stickFwd * Math.cos(h) - stickRight * Math.sin(h);
                right = stickFwd * Math.sin(h) + stickRight * Math.cos(h);
            }
            double strafe = right * STRAFE_DIRECTION * STRAFE_BOOST;

            // AUTO-AIM (hold left bumper): AutoAim reads the Limelight, turns the turret onto our
            // HIVE tag and sets flywheel + hood for the distance. It also runs the launcher.
            boolean aiming = gamepad1.left_bumper;
            String aim = "off";
            if (aiming) {
                autoAim.setEnabled(true);
                autoAim.update();
                GoalVision.Shot shot = autoAim.lastShot();
                if (shot.valid) {
                    // No turret: turn the whole robot toward the tag instead.
                    if (!turret.available()) turn = clamp(AIM_KP * (shot.tx - CAMERA_TX_OFFSET_DEG), AIM_MAX_TURN);
                    aim = String.format("tag %d  %.0f in  %s", shot.tagId, shot.distanceIn,
                            autoAim.ready() ? "READY" : "aiming...");
                } else {
                    aim = shot.status;
                }
            }

            boolean slow = gamepad1.right_trigger > TRIGGER_PRESSED;  // R2
            double speed = slow ? SPEED_SLOW : SPEED_NORMAL;
            double lf = (drive + strafe + turn) * INPUT_GAIN;
            double lb = (drive - strafe + turn) * INPUT_GAIN;
            double rf = (drive - strafe - turn) * INPUT_GAIN;
            double rb = (drive + strafe - turn) * INPUT_GAIN;
            double max = Math.max(1.0, Math.max(
                    Math.max(Math.abs(lf), Math.abs(lb)),
                    Math.max(Math.abs(rf), Math.abs(rb))));
            frontLeft.setPower(lf / max * speed);
            backLeft.setPower(lb / max * speed);
            frontRight.setPower(rf / max * speed);
            backRight.setPower(rb / max * speed);

            // ---------------- MECHANISMS (gamepad 2)
            // Intake: A toggles on/off, holding B reverses (and wins over A).
            // With a beam-break fitted, the Intake class stops itself at 4.
            if (gamepad2.a && !lastA) intakeOn = !intakeOn;
            lastA = gamepad2.a;
            if (gamepad2.b) {
                intake.reverse();
            } else if (intakeOn && !intake.isFull()) {
                if (!intake.isIntaking()) intake.start();
            } else {
                if (intake.isFull()) intakeOn = false;
                intake.stop();
            }

            if (gamepad2.y) launcher.spinUp();
            if (gamepad2.x) launcher.stop();
            // Without a beam-break the count isn't known, so fire a full load of 4.
            int toFire = intake.hasSensor() ? intake.count() : Intake.MAX_PIECES;
            if (gamepad2.right_bumper && !firing && toFire > 0) {
                intake.stop();
                launcher.fire(toFire);
                firing = true;
            }

            // Turret (operator): dpad left/right nudges it, Back/Share points it straight ahead.
            // (Manual turret control only when auto-aim isn't driving it.)
            if (!aiming) {
                if (gamepad2.dpad_right) turret.nudge(Turret.NUDGE);
                if (gamepad2.dpad_left) turret.nudge(-Turret.NUDGE);
                if (gamepad2.back) turret.center();
            }
            // While firing, every piece that leaves the launcher is no longer held.
            if (firing) {
                intake.setCount(launcher.shotsLeft());
                if (launcher.isDone()) firing = false;
            }

            // Manual count fix, one step per press.
            if (gamepad2.dpad_up && !lastUp) intake.setCount(Math.min(Intake.MAX_PIECES, intake.count() + 1));
            if (gamepad2.dpad_down && !lastDown) intake.setCount(Math.max(0, intake.count() - 1));
            lastUp = gamepad2.dpad_up;
            lastDown = gamepad2.dpad_down;

            intake.update();
            // AutoAim already ran the launcher this loop while aiming; otherwise run it here.
            if (!aiming) {
                launcher.update();
                turret.hold();
            }

            // ---------------- ALERTS
            if (intake.isFull() && !wasFull) {
                gamepad1.rumbleBlips(2);
                gamepad2.rumbleBlips(2);
            }
            wasFull = intake.isFull();

            double left = TELEOP_SECONDS - matchTimer.seconds();
            if (!endgameAlerted && left <= ENDGAME_LEFT) {
                gamepad1.rumble(800);
                gamepad2.rumble(800);
                endgameAlerted = true;
            }
            if (!parkAlerted && left <= PARK_WARNING_LEFT) {
                gamepad1.rumbleBlips(3);
                gamepad2.rumbleBlips(3);
                parkAlerted = true;
            }

            // Voltage is a slow read, so only every half second.
            if (voltTimer.seconds() > 0.5) {
                volts = RobotUtil.batteryVoltage(hardwareMap);
                voltTimer.reset();
            }

            telemetry.addData("Time left", "%.0f s%s", Math.max(0, left),
                    left <= ENDGAME_LEFT ? "  ENDGAME: FLOWERS open" : "");
            telemetry.addData("Alliance", red ? "RED" : "BLUE");
            telemetry.addData("POLLEN held", "%d / %d%s", intake.count(), Intake.MAX_PIECES, intake.isFull() ? "  FULL" : "");
            telemetry.addData("Launcher", "%.0f / %.0f RPM %s", launcher.rpm(), launcher.targetRpm(), launcher.isReady() ? "READY" : "");
            telemetry.addData("Auto-aim", aim);
            if (turret.available()) {
                telemetry.addData("Turret", "%.0f deg (servo %.2f)", turret.angleDeg(), turret.position());
            }
            telemetry.addData("Drive", "%s%s", fieldCentric ? "FIELD-centric" : "robot-centric",
                    slow ? ", SLOW" : "");
            telemetry.addData("Battery / loop", "%.2f V / %.0f ms", volts, loopMs);
            telemetry.update();
        }
        autoAim.vision.stop();
    }

    private static double clamp(double v, double limit) {
        return Math.max(-limit, Math.min(limit, v));
    }
}
