package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Flywheel launcher with a feeder that pushes POLLEN into it one at a time.
 *
 * Assumed design (TODO: change to match what the build team builds):
 *   "launcher" - flywheel motor, speed-controlled with its encoder
 *   "feeder"   - motor that pushes the next POLLEN into the flywheel
 *
 * Usage: spinUp() early (on the drive to the shooting spot), then fire(n) once aimed.
 * fire() feeds only while the flywheel is at speed, one piece every SHOT_INTERVAL seconds,
 * so each shot leaves at the same speed (consistent shots = consistent HIVE TIPs).
 *
 * If "launcher" isn't configured, everything is SIMULATED with the same timing, so autos run now.
 */
@Configurable  // public static values below can be live-edited in Panels
public class Launcher {

    // ================= TUNING SECTION =================
    public static double TARGET_RPM = 3500;      // TODO: tune for the distance to the CELL
    public static double TICKS_PER_REV = 28;     // goBILDA 5203 1:1 motor (6000 RPM). TODO: confirm
    public static double READY_TOLERANCE_RPM = 150; // "at speed" if within this
    public static double FEED_POWER = 1.0;
    public static double SHOT_INTERVAL = 0.35;   // seconds between pieces (lets the flywheel recover)
    public static double SIM_SPINUP_SECONDS = 1.0;

    // Flywheel velocity PIDF (runs on the hub's motor controller, ~20x faster than our loop).
    // Starting values use the FTC/REV recipe:
    //   F = 32767 / max ticks per second   (max = 6000 RPM * 28 ticks / 60 = 2800 t/s -> F ~ 11.7)
    //   P = 0.1 * F,   I = 0.1 * P,   D = 0
    // F does most of the work (the power needed for the target speed); P and I pull it back up
    // after a shot slows the wheel. Tune with the "Launcher Tuner" OpMode.
    public static boolean USE_CUSTOM_PIDF = true;  // false = SDK default gains
    public static double FLY_P = 1.17;  // TODO: tune - higher = faster recovery, too high = oscillates
    public static double FLY_I = 0.117; // TODO: tune - removes a steady speed shortfall
    public static double FLY_D = 0.0;   // usually not needed for a flywheel
    public static double FLY_F = 11.7;  // TODO: recompute from the real flywheel's measured max speed
    // ---- Auto-aim additions ----
    public static double IDLE_RPM = 1500;        // speed while the goal isn't in view
    public static double HOOD_MIN = 0.0;         // TODO: hood servo safe limits
    public static double HOOD_MAX = 1.0;
    public static double HOOD_SETTLE_SEC = 0.15; // wait after a big hood move before firing
    // {distance inches, hood servo position, flywheel RPM}, sorted by distance. TODO: measure.
    public static double[][] SHOT_TABLE = {
            { 30, 0.15, 2400 },
            { 45, 0.25, 2650 },
            { 60, 0.35, 2900 },
            { 80, 0.45, 3250 },
            { 100, 0.52, 3600 },
            { 125, 0.58, 4000 },
    };
    // ==================================================

    private final DcMotorEx flywheel;  // null when simulated
    private final DcMotor feeder;      // null if not configured
    private final Servo hood;          // null if not configured (no hood = RPM only)
    private double hoodPos = Double.NaN;
    private final ElapsedTime hoodTimer = new ElapsedTime();
    private boolean spinning = false;
    private double targetRpm = TARGET_RPM;  // can change per shot (AutoAim sets it from SHOT_TABLE)
    private int shotsLeft = 0;
    private final ElapsedTime spinTimer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();

    public Launcher(HardwareMap hw) {
        flywheel = hw.tryGet(DcMotorEx.class, "launcher");  // TODO: match robot configuration
        feeder = hw.tryGet(DcMotor.class, "feeder");          // TODO: match robot configuration
        hood = hw.tryGet(Servo.class, "hood");                // optional
        if (flywheel != null) {
            flywheel.setDirection(DcMotorSimple.Direction.FORWARD);  // TODO: must launch outward
            // RUN_USING_ENCODER lets setVelocity() hold a steady speed even as the battery drops.
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);  // coast, don't slam to a stop
            applyPIDF();
        }
    }

    /** Sends FLY_P/I/D/F to the motor. Call again after changing them (the tuner does). */
    public void applyPIDF() {
        if (flywheel == null || !USE_CUSTOM_PIDF) return;
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(FLY_P, FLY_I, FLY_D, FLY_F));
        appliedPIDF = new double[]{FLY_P, FLY_I, FLY_D, FLY_F};
    }

    private double[] appliedPIDF = null;

    /** True if someone changed the gains (e.g. live in Panels) since they were last sent to the motor. */
    private boolean gainsChanged() {
        return appliedPIDF == null || appliedPIDF[0] != FLY_P || appliedPIDF[1] != FLY_I
                || appliedPIDF[2] != FLY_D || appliedPIDF[3] != FLY_F;
    }

    /** Change the speed for the next shots, e.g. from SHOT_TABLE via AutoAim. TARGET_RPM is the default. */
    public void setTargetRpm(double rpm) { targetRpm = rpm; }

    public double targetRpm() { return targetRpm; }

    public void spinUp() {
        if (!spinning) spinTimer.reset();
        spinning = true;
    }

    /** Stops the flywheel and cancels any shots still waiting. */
    public void stop() {
        spinning = false;
        shotsLeft = 0;
    }

    /** Launch n pieces (spins up first if needed). */
    public void fire(int n) {
        spinUp();
        shotsLeft = Math.max(0, n);
        shotTimer.reset();
    }

    private boolean manualFeed = false;

    /**
     * Hold-to-feed (TeleOp trigger). While on, the feeder runs whenever the flywheel is at speed.
     * fire(n) is the counted version used by the auto.
     */
    public void feed(boolean on) { manualFeed = on; }

    /** Call every loop. */
    public void update() {
        if (flywheel != null) {
            if (USE_CUSTOM_PIDF && gainsChanged()) applyPIDF();  // picks up live edits from Panels
            flywheel.setVelocity(spinning ? targetRpm / 60.0 * TICKS_PER_REV : 0);
        }
        // Feed only at speed, so every piece leaves the same way.
        boolean feeding = isReady() && (shotsLeft > 0 || manualFeed);
        if (feeder != null) feeder.setPower(feeding ? FEED_POWER : 0);
        // One piece leaves every SHOT_INTERVAL while feeding.
        // TODO: if the build team adds a sensor at the flywheel, count real shots instead.
        if (feeding && shotTimer.seconds() > SHOT_INTERVAL) {
            if (shotsLeft > 0) shotsLeft--;  // hold-to-feed doesn't count shots
            shotTimer.reset();
        } else if (!feeding) {
            shotTimer.reset();
        }
    }

    public boolean isReady() {
        if (!spinning) return false;
        if (flywheel == null) return spinTimer.seconds() > SIM_SPINUP_SECONDS;
        return Math.abs(rpm() - targetRpm) < READY_TOLERANCE_RPM;
    }

    /** True when every requested piece has been launched. */
    public boolean isDone() { return shotsLeft == 0; }

    public int shotsLeft() { return shotsLeft; }

    public double rpm() {
        return flywheel == null ? (isReady() ? targetRpm : 0) : flywheel.getVelocity() / TICKS_PER_REV * 60.0;
    }

    public boolean isSimulated() { return flywheel == null; }

    // ===================== AUTO-AIM METHODS (used by AutoAim) =====================

    /** Returns {hood, rpm} for a distance, blending between SHOT_TABLE rows. */
    public static double[] lookup(double distanceIn) {
        double[][] t = SHOT_TABLE;
        if (t.length == 0) return new double[] { HOOD_MIN, TARGET_RPM };
        // Closer than the first row (or no distance yet): use the first row.
        if (Double.isNaN(distanceIn) || distanceIn <= t[0][0]) return new double[] { t[0][1], t[0][2] };
        int last = t.length - 1;
        // Farther than the last row: use the last row.
        if (distanceIn >= t[last][0]) return new double[] { t[last][1], t[last][2] };
        // In between two rows: blend them. Halfway between rows = halfway between their values.
        for (int i = 0; i < last; i++) {
            double d0 = t[i][0], d1 = t[i + 1][0];
            if (distanceIn >= d0 && distanceIn <= d1) {
                double f = (d1 == d0) ? 0 : (distanceIn - d0) / (d1 - d0);  // 0..1
                double hoodValue = t[i][1] + f * (t[i + 1][1] - t[i][1]);
                double rpmValue  = t[i][2] + f * (t[i + 1][2] - t[i][2]);
                return new double[] { hoodValue, rpmValue };
            }
        }
        return new double[] { t[last][1], t[last][2] };
    }

    /** Set the hood and flywheel speed directly, and make sure the flywheel is spinning. */
    public void set(double hoodPosition, double rpm) {
        setHood(hoodPosition);
        setTargetRpm(Math.max(0, rpm));
        spinUp();
    }

    /** Look up hood + speed for this distance from SHOT_TABLE and apply them. */
    public void setForDistance(double distanceIn) {
        double[] s = lookup(distanceIn);
        set(s[0], s[1]);
    }

    /** No target: keep the flywheel warm at IDLE_RPM so it's ready sooner. Hood stays put. */
    public void idle() {
        setTargetRpm(IDLE_RPM);
        spinUp();
    }

    /** Flywheel at speed AND hood finished moving. */
    public boolean ready() {
        boolean hoodSettled = hood == null || hoodTimer.seconds() >= HOOD_SETTLE_SEC;
        return isReady() && hoodSettled;
    }

    /** Last hood position sent (NaN before the first one). */
    public double hoodPosition() { return hoodPos; }

    /** Actual flywheel speed. Same as rpm(); AutoAim's telemetry uses this name. */
    public double currentRpm() { return rpm(); }

    /** Move the hood servo, kept inside HOOD_MIN..HOOD_MAX. */
    private void setHood(double p) {
        if (Double.isNaN(p)) return;
        double lo = Math.min(HOOD_MIN, HOOD_MAX), hi = Math.max(HOOD_MIN, HOOD_MAX);
        p = Math.max(lo, Math.min(hi, p));
        if (Double.isNaN(hoodPos) || Math.abs(p - hoodPos) > 0.02) hoodTimer.reset();  // big move: wait to settle
        if (hood != null && (Double.isNaN(hoodPos) || p != hoodPos)) hood.setPosition(p);
        hoodPos = p;
    }
}
