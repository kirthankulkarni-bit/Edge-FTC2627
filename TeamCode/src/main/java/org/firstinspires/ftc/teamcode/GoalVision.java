package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

/**
 * Finds OUR goal's AprilTag with the Limelight 3A and reports:
 *   tx         - degrees left/right of the camera's center (+ = right)   -> turret aim
 *   distanceIn - floor distance from camera to the tag, inches           -> hood + flywheel speed
 *   latencyMs  - how old the picture is                                  -> turret latency fix
 *
 * Built from Limelight's "FTC Java & Blockly Programming Guide"
 * (docs.limelightvision.io/docs/docs-limelight/apis/ftc-programming):
 *   - setup: hardwareMap.get(Limelight3A.class, "limelight"), setPollRateHz(100), start(),
 *     pipelineSwitch(n)  (fire-and-forget, so we re-check with getPipelineIndex())
 *   - getLatestResult() + isValid() + getTx()/getTy() (the guide's recommended values)
 *   - getFiducialResults() to pick OUR goal tag when more than one tag is in view
 *   - getCameraPoseTargetSpace() for 3D distance (guide lists the target-space poses as the
 *     useful ones; getTargetPoseCameraSpace is "not very useful")
 *   - getStaleness() to throw away old frames (guide: under 100 ms = good)
 *   - captureSnapshot() so you can tune the pipeline off the field
 *
 * LIMELIGHT WEB UI SETUP (http://limelight.local:5801), AprilTag pipeline in slot PIPELINE:
 *   - Family 36h11, Tag size = black square edge in mm (measure YOUR printed tag).
 *   - Advanced tab: turn ON "Full 3D" (needed for 3D distance).
 *   - Optional: ID filter = 30-45 (the HIVE CELL tags) so nothing else is ever picked up.
 *
 * DISTANCE: two methods, best one used each frame.
 *   1. 3D: straight-line camera->tag distance from the camera's pose in tag space, then the
 *      height difference is removed to get FLOOR distance. Works even though the goal tags
 *      are tilted on the goal face.
 *   2. Trig fallback from ty:  distance = (tagHeight - cameraHeight) / tan(cameraPitch + ty)
 *
 * CHECK BEFORE TUNING SHOTS: park at 36", 60", 90" (tape from camera lens to the floor under the
 * tag) and compare with telemetry. Consistently off -> DISTANCE_SCALE / DISTANCE_OFFSET_IN.
 */
@Configurable
public class GoalVision {

    // ================= TUNING SECTION =================
    public static int PIPELINE = 0;              // AprilTag pipeline slot in the Limelight UI
    // BIOBUZZ HIVE tags (Competition Manual 9.9), 4 per CELL:
    //   red  CELLs: 30-33 far side, 34-37 audience side  -> RED goal = 30..37
    //   blue CELLs: 38-41 audience side, 42-45 far side  -> BLUE goal = 38..45
    // (The old 20/24 values were DECODE's goal tags and would never match this season.)
    public static int RED_MIN_ID = 30, RED_MAX_ID = 37;
    public static int BLUE_MIN_ID = 38, BLUE_MAX_ID = 45;

    public static boolean USE_3D_POSE = true;    // false = always use the trig method
    public static double CAMERA_HEIGHT_IN = 12.0;     // TODO: floor to center of the lens
    public static double CAMERA_PITCH_DEG = 15.0;     // TODO: how far the camera tilts UP
    // BIOBUZZ tags sit on the bottom of each CELL, and the CELL tilts when the HIVE tips, so their
    // height changes during a match. The 3D method doesn't depend on it much; trig does. Measure
    // the raised CELL's tag height on a real HIVE and prefer USE_3D_POSE = true.
    public static double TAG_CENTER_HEIGHT_IN = 29.5; // TODO: floor to center of the tag (measure)

    public static double DISTANCE_SCALE = 1.0;   // true = measured * SCALE + OFFSET
    public static double DISTANCE_OFFSET_IN = 0.0;

    public static long MAX_STALENESS_MS = 100;   // older frames are ignored (Limelight guide)
    public static double FILTER_ALPHA = 0.35;    // 0..1 smoothing (lower = smoother, slower)
    public static double FILTER_RESET_MS = 300;  // tag gone this long -> start the filter fresh
    public static double TX_OFFSET_DEG = 0.0;    // + aims a bit right of the tag
    // ==================================================

    public enum Alliance { BLUE, RED }

    /** One reading. valid = false means our goal tag isn't in view (or the frame is stale). */
    public static class Shot {
        public boolean valid;
        public int tagId = -1;
        public double tx;
        public double ty;
        public double distanceIn = Double.NaN;  // filtered
        public double rawDistanceIn = Double.NaN;
        public double latencyMs;
        public long stalenessMs;
        public boolean from3d;
        public String status = "no result";
    }

    private Limelight3A limelight;
    // Start on the alliance the last BIOBUZZ auto ran (drivers can still change it in INIT).
    private Alliance alliance = BiobuzzAuto.lastAllianceRed ? Alliance.RED : Alliance.BLUE;
    private double filtered = Double.NaN;
    private long lastSeenNanos = 0;

    public GoalVision(HardwareMap hardwareMap) {
        // tryGet returns null when "limelight" isn't in the robot config: available() = false.
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight == null) return;
        limelight.setPollRateHz(100); // ask the Limelight for data 100 times per second
        limelight.start();            // start looking
        limelight.pipelineSwitch(PIPELINE);
    }

    public boolean available() { return limelight != null; }

    public void setAlliance(Alliance a) { alliance = a; }
    public Alliance alliance() { return alliance; }

    /** True if this tag belongs to one of OUR alliance's CELLs. */
    public boolean isOurTag(int id) {
        return alliance == Alliance.BLUE ? (id >= BLUE_MIN_ID && id <= BLUE_MAX_ID)
                                         : (id >= RED_MIN_ID && id <= RED_MAX_ID);
    }

    /** Our tag range as text, for telemetry. */
    public String goalIds() {
        return alliance == Alliance.BLUE ? BLUE_MIN_ID + "-" + BLUE_MAX_ID : RED_MIN_ID + "-" + RED_MAX_ID;
    }

    /** Call once per loop. */
    public Shot read() {
        Shot shot = new Shot();
        if (limelight == null) { shot.status = "no limelight"; return shot; }

        LLResult result = limelight.getLatestResult();
        if (result == null) return shot;

        // pipelineSwitch is fire-and-forget: make sure it actually took.
        if (result.getPipelineIndex() != PIPELINE) {
            limelight.pipelineSwitch(PIPELINE);
            shot.status = "switching pipeline";
            return shot;
        }
        if (!result.isValid()) { shot.status = "no targets"; return shot; }

        shot.stalenessMs = result.getStaleness();
        if (shot.stalenessMs > MAX_STALENESS_MS) { shot.status = "stale " + shot.stalenessMs + " ms"; return shot; }

        // Find OUR goal's tag among everything the Limelight sees.
        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) { shot.status = "no tags"; return shot; }
        // Each CELL has 4 tags, and other CELLs' tags may be in view too. Use the most centered
        // tag of OURS: it's the one we're pointing at, so it gives the steadiest aim.
        LLResultTypes.FiducialResult goal = null;
        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            if (!isOurTag(fiducial.getFiducialId())) continue;
            if (goal == null || Math.abs(fiducial.getTargetXDegrees()) < Math.abs(goal.getTargetXDegrees())) {
                goal = fiducial;
            }
        }
        if (goal == null) { shot.status = "goal tag not in view"; return shot; }

        shot.tagId = goal.getFiducialId();
        // Always use OUR tag's own angles (the base tx/ty can belong to a different tag).
        shot.tx = goal.getTargetXDegrees();
        shot.ty = goal.getTargetYDegrees();
        shot.tx += TX_OFFSET_DEG;
        shot.latencyMs = result.getCaptureLatency() + result.getTargetingLatency()
                + shot.stalenessMs;

        double d = Double.NaN;
        if (USE_3D_POSE) {
            d = floorDistanceFrom3d(goal.getCameraPoseTargetSpace());
            shot.from3d = !Double.isNaN(d);
        }
        if (Double.isNaN(d)) d = distanceFromTrig(shot.ty);
        if (Double.isNaN(d)) { shot.status = "bad distance (check heights/pitch)"; return shot; }

        d = d * DISTANCE_SCALE + DISTANCE_OFFSET_IN;
        shot.rawDistanceIn = d;

        long now = System.nanoTime();
        if (Double.isNaN(filtered) || (now - lastSeenNanos) / 1e6 > FILTER_RESET_MS) {
            filtered = d;
        } else {
            filtered += FILTER_ALPHA * (d - filtered);
        }
        lastSeenNanos = now;

        shot.distanceIn = filtered;
        shot.valid = true;
        shot.status = "OK";
        return shot;
    }

    /**
     * Camera position in the tag's coordinate system. Its length is the straight-line
     * camera->tag distance no matter how the tag is tilted. Remove the height difference
     * (Pythagoras) to get the distance along the floor.
     */
    private static double floorDistanceFrom3d(Pose3D cameraPoseTargetSpace) {
        if (cameraPoseTargetSpace == null) return Double.NaN;
        Position p = cameraPoseTargetSpace.getPosition();
        if (p == null) return Double.NaN;
        double x = DistanceUnit.INCH.fromUnit(p.unit, p.x);
        double y = DistanceUnit.INCH.fromUnit(p.unit, p.y);
        double z = DistanceUnit.INCH.fromUnit(p.unit, p.z);
        double straight = Math.sqrt(x * x + y * y + z * z);
        if (straight < 1.0) return Double.NaN;  // all zeros = "Full 3D" is off
        double rise = TAG_CENTER_HEIGHT_IN - CAMERA_HEIGHT_IN;
        double floorSq = straight * straight - rise * rise;
        return floorSq > 0 ? Math.sqrt(floorSq) : Double.NaN;
    }

    private static double distanceFromTrig(double ty) {
        double angle = Math.toRadians(CAMERA_PITCH_DEG + ty);
        double rise = TAG_CENTER_HEIGHT_IN - CAMERA_HEIGHT_IN;
        if (angle < Math.toRadians(1.0) || rise <= 0) return Double.NaN;
        return rise / Math.tan(angle);
    }

    /** Save what the camera sees, to tune the pipeline later (pick it in the UI's Input tab). */
    public void snapshot(String name) { if (limelight != null) limelight.captureSnapshot(name); }

    public void stop() { if (limelight != null) limelight.stop(); }
}
