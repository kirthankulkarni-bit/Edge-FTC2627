package org.firstinspires.ftc.teamcode.pedro;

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

    // ================= PATH FOLLOWING (Foresight) =================
    // ForesightTuner prints this whole block. These placeholders are deliberately gentle
    // (low gains, low speeds) so an untuned robot moves slowly instead of wildly.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        c.forwardTranslational.set(Controller.proportional(0.05));  // TODO: ForesightTuner
        c.strafeTranslational.set(Controller.proportional(0.05));   // TODO: ForesightTuner
        c.headingFeedback.set(Controller.proportional(0.5));        // TODO: ForesightTuner
        c.coast.set(Controller.proportionalFeedforward(0.0));       // TODO: ForesightTuner
        c.brake.set(Controller.proportionalFeedforward(0.0));       // TODO: ForesightTuner

        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0, 0.0));     // TODO: ForesightTuner
        c.linearBrakeCoefficients.set(Matrix.diag(0.0, 0.0));             // TODO: ForesightTuner
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0, 0.0));          // TODO: ForesightTuner

        // ESTIMATES from the spec sheet, until the tuner measures the real robot:
        //   ~412 RPM Yellow Jackets / 60 = 6.9 rev/s; with 96 mm (3.78 in) mecanum wheels
        //   6.9 rev/s * (3.78 in * pi) = ~81 in/s free speed (goBILDA 96 mm mecanum).
        //   Real robots reach ~75% of free speed forward, and mecanum strafes ~80% of that.
        c.maxAchievableForwardVelocity.set(61.0);  // TODO: ForesightTuner, inches per second
        c.maxAchievableStrafeVelocity.set(49.0);   // TODO: ForesightTuner, inches per second
        // How fast the robot slows down on its own when power is cut (in/s per second).
        // Guessed low on purpose, so Pedro starts braking early rather than late.
        c.naturalForwardDeceleration.set(40.0);    // TODO: ForesightTuner
        c.naturalStrafeDeceleration.set(40.0);     // TODO: ForesightTuner
    });

    /** Builds a ready-to-use Follower. Call once in init(). */
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig));
    }
}
