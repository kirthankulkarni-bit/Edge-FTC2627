package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Auto-aim shooter test + shot-table builder (gamepad 1 only).
 *
 * INIT:  X = blue alliance, B = red alliance (starts on the alliance of the last auto).
 * RUN:
 *   Left stick / right stick  drive (same feel as Drive TeleOp) to move between distances
 *   Right trigger   fire (feeder runs ONLY when AutoAim says ready - unless tuning mode)
 *   Y               toggle TUNING MODE (you set hood + RPM, turret still auto-aims)
 *     dpad up/down     RPM +/- 50
 *     dpad right/left  hood +/- 0.01
 *     A                save this row (distance, hood, RPM) - shown on screen to paste
 *                      into Launcher.SHOT_TABLE
 *   X               save a Limelight snapshot (for tuning the pipeline off the field)
 *   Left bumper     center the turret (and pause auto-aim while held)
 *
 * HOW TO BUILD THE TABLE (about 20 minutes):
 *   1. Park at the closest spot you'll shoot from, facing roughly at the HIVE.
 *   2. Tuning mode on. Fire, adjust hood/RPM until 5 shots in a row go in the middle.
 *      (Prefer a steeper arc that drops INTO the CELL over a fast flat shot.)
 *   3. Press A. Move back ~15-20 in. Repeat to your farthest spot.
 *   4. Copy the saved rows into Launcher.SHOT_TABLE (sorted by distance), redeploy.
 *   5. Tuning mode off, test from distances BETWEEN your rows to confirm the blending works.
 */
@TeleOp(name = "Shooter Auto-Aim + Tuning", group = "Test")
public class ShooterTurningTeleOp extends OpMode {

    // Drive (same values as Drive TeleOp)
    private static final boolean DRIVE_REVERSED = true;  // same as Drive/BIOBUZZ TeleOp
    private static final double STRAFE_DIRECTION = -1.0;
    private static final double STRAFE_BOOST = 1.15;
    private static final double INPUT_GAIN = 1.25;

    private AutoAim aim;
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private final List<String> savedRows = new ArrayList<>();
    private int snapshotCount = 0;
    private boolean prevX, prevY, prevA, prevUp, prevDown, prevLeft, prevRight;

    @Override
    public void init() {
        RobotUtil.enableBulkCaching(hardwareMap);
        telemetry = PanelsView.joined(telemetry);  // also shows in Panels (192.168.43.1:8001)

        aim = new AutoAim(hardwareMap);

        // Drive motors - Control Hub ports 0-3. The feeder is driven by Launcher ("feeder" motor).
        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) aim.setAlliance(GoalVision.Alliance.BLUE);
        if (gamepad1.b) aim.setAlliance(GoalVision.Alliance.RED);
        telemetry.addData("Alliance (X blue / B red)", aim.vision.alliance());
        telemetry.addData("Limelight", aim.vision.available() ? "found" : "MISSING - check config name");
        telemetry.addData("Turret", aim.turret.available() ? "found" : "MISSING");
        telemetry.addData("Launcher", aim.launcher.isSimulated() ? "MISSING ('launcher' motor)" : "found");
        telemetry.update();
    }

    @Override
    public void loop() {
        // ---------- drive ----------
        double drive  = -gamepad1.left_stick_y;
        double strafe =  gamepad1.left_stick_x * STRAFE_DIRECTION * STRAFE_BOOST;
        if (DRIVE_REVERSED) {  // same reversed sticks as the match TeleOps
            drive = -drive;
            strafe = -strafe;
        }
        double turn   =  gamepad1.right_stick_x;
        double fl = (drive + strafe + turn) * INPUT_GAIN;
        double bl = (drive - strafe + turn) * INPUT_GAIN;
        double fr = (drive - strafe - turn) * INPUT_GAIN;
        double br = (drive + strafe - turn) * INPUT_GAIN;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(bl)),
                Math.max(Math.abs(fr), Math.abs(br))));
        frontLeft.setPower(fl / max);
        backLeft.setPower(bl / max);
        frontRight.setPower(fr / max);
        backRight.setPower(br / max);

        // Tuning mode toggle + adjustments (edge-detected so one press = one step)
        if (gamepad1.y && !prevY) aim.setManual(!aim.manual());
        if (aim.manual()) {
            if (gamepad1.dpad_up && !prevUp) aim.adjustManual(0, 50);
            if (gamepad1.dpad_down && !prevDown) aim.adjustManual(0, -50);
            if (gamepad1.dpad_right && !prevRight) aim.adjustManual(0.01, 0);
            if (gamepad1.dpad_left && !prevLeft) aim.adjustManual(-0.01, 0);
            if (gamepad1.a && !prevA && !Double.isNaN(aim.distanceIn())) {
                savedRows.add(String.format(Locale.US, "{ %.0f, %.3f, %.0f },",
                        aim.distanceIn(), aim.manualHood(), aim.manualRpm()));
            }
        }
        // X = save a Limelight snapshot (tune the pipeline later from the web UI's Input tab)
        if (gamepad1.x && !prevX) {
            aim.vision.snapshot(String.format(Locale.US, "shot_%.0fin_%d",
                    Double.isNaN(aim.distanceIn()) ? 0 : aim.distanceIn(), ++snapshotCount));
        }
        prevX = gamepad1.x;
        prevY = gamepad1.y; prevA = gamepad1.a;
        prevUp = gamepad1.dpad_up; prevDown = gamepad1.dpad_down;
        prevLeft = gamepad1.dpad_left; prevRight = gamepad1.dpad_right;

        if (gamepad1.left_bumper) {
            aim.setEnabled(false);
            aim.turret.center();
        } else {
            aim.setEnabled(true);
        }

        // Fire: in normal mode only when everything is on target; in tuning mode once at speed.
        // (Launcher itself also refuses to feed until the flywheel is at speed.)
        boolean wantFire = gamepad1.right_trigger > 0.5;
        aim.feed(wantFire && (aim.ready() || aim.manual()));
        aim.update();  // aims the turret, sets hood/RPM, and runs the flywheel + feeder

        // ---------- telemetry ----------
        telemetry.addData("Mode", aim.manual()
                ? String.format(Locale.US, "TUNING  hood %.3f  rpm %.0f", aim.manualHood(), aim.manualRpm())
                : "AUTO (shot table)");
        aim.addTelemetry(telemetry);
        if (!savedRows.isEmpty()) {
            telemetry.addLine("--- saved rows (paste into Launcher.SHOT_TABLE) ---");
            for (String r : savedRows) telemetry.addLine(r);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        aim.feed(false);
        aim.launcher.stop();
        aim.launcher.update();
        aim.vision.stop();
    }
}
