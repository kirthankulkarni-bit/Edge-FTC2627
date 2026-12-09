package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Turret that swings the launcher left/right, so we can aim without turning the robot.
 *
 * Wiring: Axon MAX MK2 (position mode) on Control Hub servo port 0, configured as "turret".
 * A position servo goes to a number from 0.0 to 1.0; CENTER is "launcher straight ahead".
 * Angles in this class are TURRET degrees from straight ahead, positive = right.
 *
 * THREE WAYS TO AIM (call one every loop):
 *   aim(tx, latencyMs, distanceIn)  Limelight sees the HIVE tag. Pass from the LLResult:
 *       tx         = result.getTx()
 *       latencyMs  = result.getCaptureLatency() + result.getTargetingLatency() + result.getStaleness()
 *       distanceIn = distance to the tag in inches (0 if you don't know it; skips parallax fix)
 *   aimAtPoint(x, y, heading, goalX, goalY)  No tag in view: aim from odometry (e.g. Pedro pose).
 *   hold()  Nothing to aim at: stay put (still keeps the motion estimate up to date).
 * Then shoot only when onTarget() is true.
 *
 * Why it's built this way:
 *   - Aiming always computes an ABSOLUTE target angle, so a camera frame that gets reused for
 *     several loops can't make the turret keep stepping and overshoot.
 *   - Camera on the turret: tx is measured from where the turret WAS when the picture was taken,
 *     so we look up that old angle (latency compensation) instead of using where it is now.
 *   - The servo has no feedback, so we model how fast it moves. onTarget() waits until the
 *     servo should have arrived, not just until we've sent the command.
 *   - If the target is past MIN_POS/MAX_POS, onTarget() stays false instead of lying.
 *
 * If no "turret" servo is configured, available() is false and nothing moves.
 *
 * TUNE ON THE ROBOT, in this order (Hardware Check moves the turret for you):
 *   0. FULL_PWM_RANGE: leave true for Axon servos (500-2500 us = their whole programmed range).
 *      This changes what each position number means, so tune 1-3 AFTER deciding this.
 *   1. CENTER: position where the launcher points straight ahead.
 *   2. MIN_POS / MAX_POS: as far as it can safely swing each way (no hitting, no pulled wires).
 *   3. POS_PER_DEGREE: servo units per degree of TURRET rotation = 1 / (servo range in degrees),
 *      divided by the gear ratio (servo turns 2x per turret turn -> halve the degrees per unit).
 *      Check it: command +45 deg with setAngleDeg(45) and measure the turret with a protractor.
 *   4. DIRECTION: if the tag is to the right and the turret turns LEFT, set -1.
 *   5. SERVO_SPEED_POS_PER_SEC: command MIN_POS -> MAX_POS, time it, (MAX-MIN)/seconds.
 *      Too high = onTarget() says ready too early. Too low = you wait a bit longer than needed.
 *   6. Camera/pivot offsets (only if you use the distance or odometry aiming).
 */
@Configurable  // public static values below can be live-edited in Panels
public class Turret {

    // ================= TUNING SECTION =================
    // --- Servo mapping ---
    public static double CENTER = 0.5;           // TODO: launcher pointing straight ahead
    public static double MIN_POS = 0.2;          // TODO: safe limit one way
    public static double MAX_POS = 0.8;          // TODO: safe limit the other way
    // Axon MAX MK2: range is set with the Axon programmer (180 deg is common, up to 355).
    // Use 1.0 / that range, then divide by any gear ratio.
    public static double POS_PER_DEGREE = 1.0 / 180.0;  // TODO: confirm the programmed range
    public static double DIRECTION = 1.0;        // -1 if it turns away from the tag
    public static boolean FULL_PWM_RANGE = true; // Axon expects 500-2500 us; SDK default is 600-2400

    // --- Aiming ---
    public static boolean CAMERA_ON_TURRET = false; // our Limelight is fixed on the robot body
    public static double AIM_GAIN = 1.0;         // fraction of the error fixed per update (lower = smoother)
    public static double AIM_TOLERANCE_DEG = 1.5;// how close counts as "on target"
    public static double DEADBAND_DEG = 0.3;     // ignore corrections smaller than this (no jitter)
    public static double DEFAULT_LATENCY_MS = 30;// used by aim(tx) when you don't pass latency

    // --- Servo speed model (no feedback wire, so we estimate where it actually is) ---
    public static double SERVO_SPEED_POS_PER_SEC = 2.0; // TODO: measure (see step 5)

    // --- Body-mounted camera, relative to the TURRET PIVOT (inches). Fixes parallax up close. ---
    public static double CAM_FWD_IN = 0;         // camera is this far in front of the pivot
    public static double CAM_RIGHT_IN = 0;       // camera is this far right of the pivot
    public static double CAM_YAW_DEG = 0;        // camera turned this many degrees right

    // --- Turret pivot relative to robot center (inches), for aimAtPoint() with odometry ---
    public static double PIVOT_FWD_IN = 0;
    public static double PIVOT_LEFT_IN = 0;

    // --- Manual ---
    public static double NUDGE = 0.01;           // manual step per loop while a button is held
    // ==================================================

    private final Servo servo;  // null if not configured

    private double pos = CENTER;          // last commanded position (clamped)
    private double est = CENTER;          // estimated actual position
    private double lastSent = Double.NaN;
    private long lastUpdateNanos = 0;
    private long startupSettledNanos = Long.MAX_VALUE; // real start position is unknown until then
    private double aimErrorDeg = Double.POSITIVE_INFINITY; // target minus where we can reach

    // History of estimated positions, for latency compensation.
    private static final int HIST = 128;
    private static final long HIST_MIN_SPACING_NANOS = 2_000_000L; // 2 ms
    private final long[] histT = new long[HIST];
    private final double[] histPos = new double[HIST];
    private int histHead = -1;
    private int histCount = 0;

    public Turret(HardwareMap hw) {
        servo = hw.tryGet(Servo.class, "turret");  // Control Hub servo port 0
        if (servo != null && FULL_PWM_RANGE && servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
    }

    public boolean available() { return servo != null; }

    // ---------------------------------------------------------------- aiming

    /** Aim with the Limelight, default latency, no parallax fix. */
    public boolean aim(double tx) { return aim(tx, DEFAULT_LATENCY_MS, 0); }

    /** Aim with the Limelight, real latency, no parallax fix. */
    public boolean aim(double tx, double latencyMs) { return aim(tx, latencyMs, 0); }

    /**
     * Aim at a tag tx degrees right of the camera's center. Call every loop while aiming.
     * @param latencyMs  how old the picture is (capture + targeting + staleness)
     * @param distanceIn distance from camera to tag in inches, or 0 if unknown
     * @return onTarget()
     */
    public boolean aim(double tx, double latencyMs, double distanceIn) {
        update();
        if (Double.isNaN(tx)) { aimErrorDeg = Double.POSITIVE_INFINITY; return false; }

        double targetDeg;
        if (CAMERA_ON_TURRET) {
            // tx is relative to where the turret pointed when the frame was captured.
            long captureNanos = System.nanoTime() - (long) (Math.max(0, latencyMs) * 1e6);
            targetDeg = posToDeg(estimatedPosAt(captureNanos)) + tx;
        } else {
            targetDeg = bodyCameraToTurretDeg(tx, distanceIn);
        }
        return goToAngle(targetDeg, AIM_GAIN);
    }

    /**
     * Aim at a field point using odometry (e.g. Pedro Pathing pose). Use when the tag isn't visible.
     * Field units must match the pivot offsets (inches). Heading in radians, counter-clockwise +.
     * @return onTarget()
     */
    public boolean aimAtPoint(double robotX, double robotY, double headingRad,
                              double goalX, double goalY) {
        update();
        double c = Math.cos(headingRad), s = Math.sin(headingRad);
        double px = robotX + PIVOT_FWD_IN * c - PIVOT_LEFT_IN * s;
        double py = robotY + PIVOT_FWD_IN * s + PIVOT_LEFT_IN * c;
        double bearing = Math.atan2(goalY - py, goalX - px);
        double leftRad = wrapRad(bearing - headingRad);   // + = left of robot's nose
        return goToAngle(-Math.toDegrees(leftRad), 1.0);  // turret + = right
    }

    /** Keep the current command. Call each loop when there's nothing to aim at. */
    public void hold() { update(); }

    /** Point straight ahead. */
    public void center() { goToAngle(0, 1.0); }

    /** Move by a small amount (manual control). Positive = DIRECTION's "right". */
    public void nudge(double amount) {
        setPosition(pos + DIRECTION * amount);
        aimErrorDeg = Double.POSITIVE_INFINITY;  // manual mode: not "on target" for shooting
    }

    /**
     * True when the last aim target is reachable, within tolerance, and the servo should have
     * physically arrived. Gate the launcher on this.
     */
    public boolean onTarget() {
        update();
        boolean settled = System.nanoTime() >= startupSettledNanos
                && Math.abs(est - pos) <= AIM_TOLERANCE_DEG * Math.abs(POS_PER_DEGREE);
        return settled && Math.abs(aimErrorDeg) < AIM_TOLERANCE_DEG;
    }

    // ---------------------------------------------------------------- low level

    /** Turn the turret to an angle (degrees from straight ahead, + = right). Clamped to limits. */
    public void setAngleDeg(double deg) {
        setPosition(CENTER + DIRECTION * deg * POS_PER_DEGREE);
    }

    /** Sets the servo, clamped to the safe range. Only sends when the value changes. */
    public void setPosition(double p) {
        update();  // advance the motion estimate with the OLD command first
        if (Double.isNaN(p)) return;
        double lo = Math.min(MIN_POS, MAX_POS), hi = Math.max(MIN_POS, MAX_POS);
        pos = Math.max(lo, Math.min(hi, p));
        if (servo != null && pos != lastSent) {
            if (Double.isNaN(lastSent)) {
                // First command: we don't know where the servo really started, so assume
                // the worst case (full swing) before trusting onTarget().
                startupSettledNanos = System.nanoTime()
                        + (long) ((hi - lo) / Math.max(1e-3, SERVO_SPEED_POS_PER_SEC) * 1e9);
            }
            servo.setPosition(pos);
            lastSent = pos;
        }
    }

    /** Advance the "where is the servo really" estimate. Called by everything; safe to call more. */
    public void update() {
        long now = System.nanoTime();
        if (lastUpdateNanos != 0) {
            double maxStep = SERVO_SPEED_POS_PER_SEC * (now - lastUpdateNanos) / 1e9;
            est += Math.max(-maxStep, Math.min(maxStep, pos - est));
        }
        lastUpdateNanos = now;
        record(now, est);
    }

    /** Commanded position (0..1). */
    public double position() { return pos; }

    /** Commanded turret angle from straight ahead, in degrees (+ = right). */
    public double angleDeg() { return posToDeg(pos); }

    /** Estimated ACTUAL turret angle (where the servo should be by now). */
    public double estimatedAngleDeg() { update(); return posToDeg(est); }

    /** Degrees between the last aim target and what we can reach (huge if target is out of range). */
    public double aimErrorDeg() { return aimErrorDeg; }

    // ---------------------------------------------------------------- helpers

    private boolean goToAngle(double targetDeg, double gain) {
        double current = angleDeg();
        double err = targetDeg - current;
        if (Math.abs(err) > DEADBAND_DEG) setAngleDeg(current + gain * err);
        else update();
        aimErrorDeg = targetDeg - angleDeg();  // stays large if clamped at a limit
        return onTarget();
    }

    /** Body camera sees the tag at tx; convert to the angle the turret pivot must point. */
    private static double bodyCameraToTurretDeg(double tx, double distanceIn) {
        double camDeg = tx + CAM_YAW_DEG;
        if (distanceIn <= 0) return camDeg;  // no distance: assume camera sits on the pivot
        double t = Math.toRadians(camDeg);
        double fwd = CAM_FWD_IN + distanceIn * Math.cos(t);
        double right = CAM_RIGHT_IN + distanceIn * Math.sin(t);
        return Math.toDegrees(Math.atan2(right, fwd));
    }

    private static double posToDeg(double p) {
        return (p - CENTER) / POS_PER_DEGREE * DIRECTION;
    }

    private static double wrapRad(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    private void record(long t, double p) {
        if (histCount > 0 && t - histT[histHead] < HIST_MIN_SPACING_NANOS) {
            histPos[histHead] = p;  // too soon: refresh the newest sample instead of adding one
            return;
        }
        histHead = (histHead + 1) % HIST;
        histT[histHead] = t;
        histPos[histHead] = p;
        if (histCount < HIST) histCount++;
    }

    /** Estimated servo position at an earlier time (linear interpolation in the history). */
    private double estimatedPosAt(long t) {
        if (histCount == 0 || t >= histT[histHead]) return est;
        int newer = histHead;
        for (int i = 1; i < histCount; i++) {
            int older = (histHead - i + HIST) % HIST;
            if (histT[older] <= t) {
                long span = histT[newer] - histT[older];
                if (span <= 0) return histPos[older];
                double f = (double) (t - histT[older]) / span;
                return histPos[older] + f * (histPos[newer] - histPos[older]);
            }
            newer = older;
        }
        return histPos[newer];  // older than everything we kept: use the oldest
    }
}