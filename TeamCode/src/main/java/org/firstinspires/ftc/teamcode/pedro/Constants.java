package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Everything Pedro needs to know about our robot, in one place.
 *
 * A Follower is built from three parts:
 *   1. Drivetrain - which motors drive the robot (our goBILDA Strafer mecanum)
 *   2. Localizer  - how the robot knows where it is (goBILDA Pinpoint)
 *   3. Algorithm  - how Pedro steers along a path (Foresight)
 *
 * Every value marked TODO is a placeholder so the code compiles before the robot is ready.
 * Replace each one with the number the matching tuner prints (see teamcode/pedro/procedures).
 * Do NOT run a Pedro path on the real robot until the TODOs are filled in.
 */
public class Constants {

    // ================= DRIVETRAIN =================
    // Names match the Driver Hub robot configuration exactly (all on the Control Hub):
    //   port 0 frontLeft, port 1 frontRight, port 2 backLeft, port 3 backRight.
    // Directions are the usual goBILDA mecanum setup (left side reversed).
    // TODO: confirm with MecanumTuner on the real robot.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.backLeftName.set("backLeft");
        c.frontRightName.set("frontRight");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // ================= LOCALIZER (Pinpoint) =================
    // goBILDA Pinpoint on Control Hub I2C bus 1, named "pinpoint", with two 4-bar pods:
    //   X pod (rolls forward/back) at the BACK of the robot  -> Pinpoint X port
    //   Y pod (rolls left/right)   at the FRONT of the robot -> Pinpoint Y port
    // Offsets are in MILLIMETERS from the robot's center (the build team measures in mm):
    //   xPodOffset = how far the X pod sits LEFT (+) or RIGHT (-) of center
    //   yPodOffset = how far the Y pod sits in FRONT (+) of center (it's at the front, so positive)
    // PinpointTuner can also measure the offsets and directions for us.
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.4515287744717336);  // Pinpoint Tuner 2026-12-05 (inches)
        c.yPodOffset.set(7.479867409533403);   // Pinpoint Tuner 2026-12-05 (inches)
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);   // Pinpoint Tuner
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);  // Pinpoint Tuner: Y pod counts backwards
        c.globalDistanceUnit.set(DistanceUnit.INCH);  // Pedro poses stay in inches
        c.offsetUnits.set(DistanceUnit.INCH);  // tuner output is in inches
    });

    // Full-power speeds (in/s). TODO: ForesightTuner measures the real ones.
    public static double MAX_FORWARD_VEL = 68.72409350745536;  // Foresight Tuner
    public static double MAX_STRAFE_VEL = 58.42233411543759;   // Foresight Tuner

    // ================= PATH FOLLOWING (Foresight) =================
    // ForesightTuner prints this whole block. These placeholders are deliberately gentle
    // (low gains, low speeds) so an untuned robot moves slowly instead of wildly.
    // Foresight Tuner results, 2026-12-05.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(1.8943474313671818);
        Controller secondaryTranslationalForward = Controller.proportional(0.6999107579945645);
        Controller primaryTranslationalLateral = Controller.proportional(2.0245679907199094);
        Controller secondaryTranslationalLateral = Controller.proportional(0.7480237751179674);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.016511551587182694));
        c.brake.set(Controller.proportionalFeedforward(0.014034818849105289));

        c.headingFeedback.set(Controller.proportional(1.2));  // tuner said 196.7 (jerked); 1.2 picked with Path Tune Test
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.058867526552691146, 0.005557085329887603));

        c.linearBrakeCoefficients.set(Matrix.diag(0.12527352422672833, 0.0901043465237921));
        c.quadraticBrakeCoefficients.set(Matrix.diag(-1.4350467783391237E-4, 6.408531087127841E-4));

        c.maxAchievableForwardVelocity.set(MAX_FORWARD_VEL);
        c.maxAchievableStrafeVelocity.set(MAX_STRAFE_VEL);
        c.naturalForwardDeceleration.set(40.94340455016126);
        c.naturalStrafeDeceleration.set(82.86773385924603);
    });

    // ================= AUTO SPEED LIMIT =================
    // Our drive motors are fast, so autos cap path speed at this fraction of top speed for accuracy.
    // 0.5 = half speed. Raise toward 1.0 once the auto is reliable. Only affects autos
    // (anything built with create()); TeleOp and the tuners are not limited.
    public static double AUTO_SPEED = 0.5;

    // Battery compensation: tuning was done at ~12.7 V. As the battery drains, the same power
    // gives less push, so scale power up by NOMINAL_VOLTAGE / current voltage. Keeps autos
    // consistent from a fresh battery to a tired one.
    public static double NOMINAL_VOLTAGE = 12.7;

    /** Builds a ready-to-use Follower. Call once in init(). */
    public static Follower create(HardwareMap h) {
        // Speed limit the RIGHT way: cap the path's target velocity. Pedro still has full motor
        // power for braking and staying on the path (scaling raw power halved those too, and the
        // robot overshot into the wall).
        foresightConfig.maxVelocityConstraint.set(MAX_FORWARD_VEL * AUTO_SPEED);
        final VoltageSensor battery = h.voltageSensor.iterator().next();
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig) {
                    private final ElapsedTime voltageTimer = new ElapsedTime();
                    private double comp = 1.0;

                    @Override
                    public void applyDrive(DrivePowers p) {
                        // Read the battery twice a second (reading every loop slows the loop down).
                        if (voltageTimer.seconds() > 0.5 || comp == 1.0) {
                            double v = battery.getVoltage();
                            if (v > 6) comp = Math.max(0.85, Math.min(1.3, NOMINAL_VOLTAGE / v));
                            voltageTimer.reset();
                        }
                        // Only battery compensation here; the speed limit is maxVelocityConstraint above.
                        double k = comp;
                        super.applyDrive(new DrivePowers(p.forward() * k, p.strafe() * k, p.turn() * k));
                    }
                },
                new Foresight(foresightConfig));
    }
}
