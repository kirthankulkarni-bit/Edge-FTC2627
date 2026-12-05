package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Quick path-following tuner: drives a straight line forward and back so you can adjust the
 * Foresight gains live (no full re-tune). Gamepad 1, ONLY while stopped:
 *   dpad up/down    = pick a setting
 *   dpad right/left = raise / lower it
 *   A = run forward then back     B = stop now
 * Jerks forward/back on the line -> lower "Translational x".
 * Wiggles / rotates side to side  -> lower "Heading kP".
 * Send the numbers that look smooth; they go into pedro/Constants.java.
 */
@TeleOp(name = "Path Tune Test", group = "Test")
public class PathTuneTest extends OpMode {

    // Foresight Tuner values (pedro/Constants.java), used as the 1.0x baseline.
    static final double FWD_PRIMARY = 1.8943474313671818, FWD_SECONDARY = 0.6999107579945645;
    static final double LAT_PRIMARY = 2.0245679907199094, LAT_SECONDARY = 0.7480237751179674;

    private final String[] names = {"Heading kP", "Translational x", "Speed", "Distance (in)"};
    private final double[] vals = {196.73900279283868, 1.0, 0.5, 36};
    private int sel = 0;
    private boolean lastUp, lastDown, lastLeft, lastRight;

    private Follower follower;
    private enum State { IDLE, FORWARD, BACK }
    private State state = State.IDLE;

    @Override
    public void init() {
        telemetry.addLine("Robot needs ~4 ft clear in FRONT. Press START, then A to run.");
    }

    @Override
    public void loop() {
        if (state == State.IDLE) adjust();
        if (gamepad1.b && follower != null) { follower.stop(); state = State.IDLE; }

        if (state == State.IDLE && gamepad1.a) {
            apply();
            follower = Constants.create(hardwareMap);
            follower.setPose(new Pose(0, 0, 0));
            follower.follow(line(new Pose(0, 0, 0), new Pose(vals[3], 0, 0)).constant(0));
            state = State.FORWARD;
        }

        if (follower != null) {
            follower.update();
            if (state == State.FORWARD && !follower.isBusy()) {
                follower.follow(line(new Pose(vals[3], 0, 0), new Pose(0, 0, 0)).constant(0));
                state = State.BACK;
            } else if (state == State.BACK && !follower.isBusy()) {
                follower.stop();
                state = State.IDLE;
            }
        }

        for (int i = 0; i < names.length; i++) {
            telemetry.addData((i == sel ? "> " : "  ") + names[i], "%.3f", vals[i]);
        }
        telemetry.addData("State", state);
        if (follower != null) {
            Pose p = follower.pose();
            telemetry.addData("x / y / heading", "%.1f / %.1f / %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        }
        telemetry.addLine("A = run   B = stop   dpad = change (only while IDLE)");
    }

    private void adjust() {
        if (gamepad1.dpad_up && !lastUp) sel = (sel + names.length - 1) % names.length;
        if (gamepad1.dpad_down && !lastDown) sel = (sel + 1) % names.length;
        int dir = (gamepad1.dpad_right && !lastRight) ? 1 : (gamepad1.dpad_left && !lastLeft) ? -1 : 0;
        if (dir != 0) {
            switch (sel) {
                case 0: case 1: vals[sel] *= dir > 0 ? 1.25 : 0.8; break;     // gains: 25% steps
                case 2: vals[2] = clamp(vals[2] + 0.05 * dir, 0.2, 1.0); break;
                case 3: vals[3] = clamp(vals[3] + 6 * dir, 12, 60); break;
            }
        }
        lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left; lastRight = gamepad1.dpad_right;
    }

    private void apply() {
        double t = vals[1];
        Constants.foresightConfig.headingFeedback.set(Controller.proportional(vals[0]));
        Constants.foresightConfig.forwardTranslational.set(
                Controller.piecewise(Controller.proportional(FWD_SECONDARY * t))
                        .put(2.5, Controller.proportional(FWD_PRIMARY * t)));
        Constants.foresightConfig.strafeTranslational.set(
                Controller.piecewise(Controller.proportional(LAT_SECONDARY * t))
                        .put(2.5, Controller.proportional(LAT_PRIMARY * t)));
        Constants.AUTO_SPEED = vals[2];
    }

    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
}
