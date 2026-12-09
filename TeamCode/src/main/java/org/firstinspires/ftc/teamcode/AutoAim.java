package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Ties it together. Every loop:
 *   Limelight sees our goal tag -> turret turns toward it (tx),
 *                                  hood + flywheel set from the distance.
 *   Tag lost briefly            -> keep the last distance (so a blink doesn't drop the flywheel).
 *   Tag lost for a while        -> flywheel idles, turret holds.
 * ready() is true only when turret, hood and flywheel are ALL on target: fire only then.
 *
 * Use it in any OpMode:
 *   AutoAim aim = new AutoAim(hardwareMap);
 *   aim.setAlliance(GoalVision.Alliance.RED);
 *   loop:  aim.update();  if (aim.ready() && gamepad1.right_trigger > 0.5) feed();
 */
@Configurable
public class AutoAim {

    public static double LOST_HOLD_MS = 500;   // keep using the last distance this long

    public final GoalVision vision;
    public final Turret turret;
    public final Launcher launcher;

    private GoalVision.Shot lastShot = new GoalVision.Shot();
    private double lastDistance = Double.NaN;
    private long lastSeenNanos = 0;
    private boolean turretOnTarget = false;
    private boolean enabled = true;

    // Manual mode (for tuning the shot table): you choose hood + RPM, turret still auto-aims.
    private boolean manual = false;
    private double manualHood = 0.3, manualRpm = 2800;

    public AutoAim(HardwareMap hw) {
        vision = new GoalVision(hw);
        turret = new Turret(hw);
        launcher = new Launcher(hw);
    }

    public void setAlliance(GoalVision.Alliance a) { vision.setAlliance(a); }

    public void setEnabled(boolean on) { enabled = on; }

    public void update() {
        lastShot = vision.read();
        long now = System.nanoTime();

        if (!enabled) {
            turret.hold();
            turretOnTarget = false;
            launcher.stop();
            launcher.update();  // actually sends the stop to the motors
            return;
        }

        if (lastShot.valid) {
            turretOnTarget = turret.aim(lastShot.tx, lastShot.latencyMs, lastShot.distanceIn);
            lastDistance = lastShot.distanceIn;
            lastSeenNanos = now;
        } else {
            turret.hold();
            turretOnTarget = false;
        }

        boolean distanceFresh = !Double.isNaN(lastDistance)
                && (now - lastSeenNanos) / 1e6 < LOST_HOLD_MS;

        if (manual) launcher.set(manualHood, manualRpm);
        else if (distanceFresh) launcher.setForDistance(lastDistance);
        else launcher.idle();

        // The set/idle calls above only choose a speed; update() is what sends it to the
        // flywheel motor and runs the feeder. Without it the flywheel never spins.
        launcher.update();
    }

    /** Hold the feeder on (true) or off (false). It only actually feeds while the flywheel is at speed. */
    public void feed(boolean on) { launcher.feed(on); }

    /** Safe to fire: tag in view, turret aimed, hood settled, flywheel at speed. */
    public boolean ready() {
        return enabled && lastShot.valid && turretOnTarget && launcher.ready();
    }

    public double distanceIn() { return lastDistance; }
    public GoalVision.Shot lastShot() { return lastShot; }

    // ---- manual tuning helpers ----
    public void setManual(boolean on) {
        if (on && !manual) {
            double[] s = Launcher.lookup(lastDistance);  // start from what the table says now
            manualHood = s[0];
            manualRpm = s[1];
        }
        manual = on;
    }
    public boolean manual() { return manual; }
    public void adjustManual(double dHood, double dRpm) {
        manualHood = Math.max(0, Math.min(1, manualHood + dHood));
        manualRpm = Math.max(0, manualRpm + dRpm);
    }
    public double manualHood() { return manualHood; }
    public double manualRpm() { return manualRpm; }

    public void addTelemetry(Telemetry t) {
        GoalVision.Shot s = lastShot;
        t.addData("Alliance / goal tags", vision.alliance() + " / " + vision.goalIds()
                + (lastShot.valid ? "  (using " + lastShot.tagId + ")" : ""));
        t.addData("Limelight", s.status);
        if (s.valid) {
            t.addData("Distance (in)", "%.1f  raw %.1f  via %s",
                    s.distanceIn, s.rawDistanceIn, s.from3d ? "3D pose" : "trig");
            t.addData("tx / ty (deg)", "%.2f / %.2f", s.tx, s.ty);
            t.addData("Latency / staleness (ms)", "%.0f / %d", s.latencyMs, s.stalenessMs);
        }
        t.addData("Turret angle (deg)", "%.1f  aimErr %.1f", turret.angleDeg(), turret.aimErrorDeg());
        t.addData("Hood", "%.3f", launcher.hoodPosition());
        t.addData("Flywheel RPM", "%.0f / %.0f", launcher.currentRpm(), launcher.targetRpm());
        t.addData(">>> READY", ready() ? "FIRE" : "wait");
    }
}

