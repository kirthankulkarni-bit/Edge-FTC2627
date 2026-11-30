package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Turret that swings the launcher left/right, so we can aim without turning the robot.
 *
 * Wiring: Axon MAX MK2 (position mode) on Control Hub servo port 0, configured as "turret".
 * A position servo goes to a number from 0.0 to 1.0; 0.5 is the middle of its travel.
 *
 * Aiming uses the Limelight's tx (how far left/right of center the HIVE tag is, in degrees):
 *   - Camera ON the turret: each loop nudges the turret toward the tag until tx is ~0.
 *   - Camera on the robot BODY: the turret jumps straight to the angle the tag is at.
 * Set CAMERA_ON_TURRET to match how the Limelight is mounted.
 *
 * If no "turret" servo is configured, available() is false and nothing moves.
 *
 * TUNE ON THE ROBOT (Hardware Check moves the turret for you):
 *   1. CENTER: the position where the launcher points straight ahead.
 *   2. MIN_POS / MAX_POS: as far as it can safely swing each way (no hitting, no pulled wires).
 *   3. POS_PER_DEGREE: servo units per degree of TURRET rotation.
 *      Example: a 300-degree servo with no gearing = 1/300 = 0.0033.
 *      With gearing, divide by the gear ratio (servo turns 2x per turret turn -> 0.0067).
 *   4. DIRECTION: if the tag is to the right and the turret turns LEFT, set -1.
 */
@Configurable  // public static values below can be live-edited in Panels
public class Turret {

    // ================= TUNING SECTION =================
    public static double CENTER = 0.5;           // TODO: launcher pointing straight ahead
    public static double MIN_POS = 0.2;          // TODO: safe limit one way
    public static double MAX_POS = 0.8;          // TODO: safe limit the other way
    // Axon MAX MK2: its range is set with the Axon programmer. 180 degrees is the usual setting;
    // if yours is programmed differently (up to 355), use 1.0 / that. Divide by any gear ratio.
    public static double POS_PER_DEGREE = 1.0 / 180.0;  // TODO: confirm the range programmed into the servo
    public static double DIRECTION = 1.0;        // -1 if it turns away from the tag
    public static double AIM_GAIN = 0.6;         // camera-on-turret: fraction of tx corrected per loop
    public static double AIM_TOLERANCE_DEG = 1.5;
    public static boolean CAMERA_ON_TURRET = false; // our Limelight is fixed on the robot body
    public static double NUDGE = 0.01;           // manual step per loop while a button is held
    // ==================================================

    private final Servo servo;  // null if not configured
    private double pos = CENTER;
    private double lastSent = Double.NaN;

    public Turret(HardwareMap hw) {
        servo = hw.tryGet(Servo.class, "turret");  // Control Hub servo port 0
    }

    public boolean available() { return servo != null; }

    /** Point straight ahead. */
    public void center() { setPosition(CENTER); }

    /** Move by a small amount (manual control). Positive = DIRECTION's "right". */
    public void nudge(double amount) { setPosition(pos + DIRECTION * amount); }

    /**
     * One step of aiming at a tag that is tx degrees to the right of the camera's center.
     * Call every loop while aiming. Returns true when the turret is on target.
     */
    public boolean aim(double tx) {
        if (CAMERA_ON_TURRET) {
            // The camera turns with the turret, so tx shrinks as we turn: step toward it.
            setPosition(pos + DIRECTION * tx * POS_PER_DEGREE * AIM_GAIN);
            return Math.abs(tx) < AIM_TOLERANCE_DEG;
        }
        // Camera is fixed on the body: tx is the angle from straight ahead, so go there directly.
        setPosition(CENTER + DIRECTION * tx * POS_PER_DEGREE);
        return true;
    }

    /** Sets the servo, clamped to the safe range. Only sends when the value changes. */
    public void setPosition(double p) {
        pos = Math.max(MIN_POS, Math.min(MAX_POS, p));
        if (servo != null && pos != lastSent) {
            servo.setPosition(pos);
            lastSent = pos;
        }
    }

    public double position() { return pos; }

    /** Turret angle from straight ahead, in degrees (positive = DIRECTION's "right"). */
    public double angleDeg() { return (pos - CENTER) / POS_PER_DEGREE * DIRECTION; }
}
