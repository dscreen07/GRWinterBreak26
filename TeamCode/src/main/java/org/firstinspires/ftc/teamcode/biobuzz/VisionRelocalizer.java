package org.firstinspires.ftc.teamcode.biobuzz;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;       // Pedro 3.x
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants.Cell;

import java.util.List;

/**
 * Turns Limelight tag detections into x/y corrections for the follower pose.
 *
 *   1. UP vs DOWN is decided from the tag's HEIGHT (robot-space up component): up tags ~49.8 in,
 *      down tags ~35.5 in. In x/y the two states are only ~1.5 in apart, so height is the reliable signal.
 *   2. Heading comes from Pinpoint. Solve x/y from the tag's robot-frame offset and its known field position.
 *   3. Reject anything that disagrees with odometry by more than MAX_RESIDUAL_IN.
 *
 * Limelight UI setup: AprilTag pipeline, 36h11, tag size 82.5 mm, camera pose relative to robot center
 * entered correctly (incl. 42.2° pitch), LEDs off.
 */
public class VisionRelocalizer {
    private static final double M_TO_IN = 39.3701;

    // ---- Camera -> robot transform, done HERE (not in the Limelight UI). ----
    // We read the tag in CAMERA space (relative to the lens, no robot setup involved) and apply the
    // camera's mounting ourselves. In the Limelight UI, LL Forward/Right/Up/Roll/Pitch/Yaw can all be 0:
    // camera-space results don't use them.
    //
    // Limelight camera space (VERIFY with telemetry): x = RIGHT, y = DOWN, z = OUT of the lens.
    public static int CS_RIGHT_AXIS = 0; public static double CS_RIGHT_SIGN = 1;
    public static int CS_DOWN_AXIS = 1;  public static double CS_DOWN_SIGN = 1;
    public static int CS_OUT_AXIS = 2;   public static double CS_OUT_SIGN = 1;

    // Lens position relative to the ODOMETRY center (inches) and tilt (degrees up from horizontal).
    public static double CAM_FWD_IN = 7.039;    // comp bot: lens 3.263 in from front edge; odometry center 10.302 in from front
    public static double CAM_LEFT_IN = -0.118;  // comp bot: lens 6.012 in from left edge; odometry center 5.894 in from left (lens is 0.118 in RIGHT)
    public static double CAM_UP_IN = 8.817;     // comp bot: lens height above floor
    public static double CAM_YAW_DEG = -4.9;   // comp bot: square start read 85.1 (2026-12-03). Camera points ~5 deg right.
    public static double CAM_PITCH_DEG = 44.0;  // comp bot: fitted 2026-12-03 from an UP-cell tag (camera space -5.6, -2.5, 56.4)

    // ---- tuning ----
    public static double Z_TOL_IN = 6.5;              // tag height must be within this of 49.8 or 35.5 (states are 14.3 in apart)
    public static double MAX_RESIDUAL_IN = 6.0;
    public static double MAX_SPEED_IN_PER_S = 4.0;
    public static double MAX_TURN_RAD_PER_S = 0.3;
    public static double BLEND = 0.15;               // low = smoother (filters frame-to-frame noise), high = faster
    public static long   MAX_STALENESS_MS = 100;

    private final Limelight3A limelight;
    private final HiveTracker hives;

    /** false = compute and report only, never move the pose (bring-up mode). */
    public boolean applyCorrections = true;

    // telemetry
    public int lastTagsUsed = 0;
    public double lastResidual = Double.NaN;
    public boolean lastApplied = false;
    public int rawId = -1;           // raw values below are always from the LOWEST visible tag ID, so they don't jump between tags
    public double rawFwd = Double.NaN, rawLeft = Double.NaN, rawUp = Double.NaN;   // inches, robot frame
    public double camRight = Double.NaN, camDown = Double.NaN, camOut = Double.NaN;   // same tag, camera space, inches
    public double rawTx = Double.NaN;   // degrees left/right of the image center for that same tag (0 = on the crosshair)
    public double visionX = Double.NaN, visionY = Double.NaN;   // robot position from tags this frame (averaged), follower frame
    // Diagnostics, filled even when a tag is rejected: what vision thinks, and why it was thrown out.
    public double diagX = Double.NaN, diagY = Double.NaN, diagResidual = Double.NaN;
    public String lastReject = "none yet";

    public VisionRelocalizer(Limelight3A limelight, HiveTracker hives) {
        this.limelight = limelight;
        this.hives = hives;
    }

    public void start(int pipeline) {
        limelight.pipelineSwitch(pipeline);
        limelight.start();
    }

    private static double axis(Pose3D p, int i, double sign) {
        double v = (i == 0) ? p.getPosition().x : (i == 1) ? p.getPosition().y : p.getPosition().z;
        return sign * v * M_TO_IN;
    }

    /** Call once per loop AFTER follower.update(). */
    public void update(Follower follower, long nowMs) {
        Pose odom = follower.pose();
        Velocity v = follower.velocity();
        double speed = Math.hypot(v.vx, v.vy);
        double turnRate = Math.abs(v.omega);
        lastApplied = false;
        lastTagsUsed = 0;
        rawId = -1;

        LLResult r = limelight.getLatestResult();
        if (r == null) { lastReject = "no result"; return; }
        if (!r.isValid()) { lastReject = "result not valid (no target)"; return; }
        if (r.getStaleness() > MAX_STALENESS_MS) { lastReject = "stale result"; return; }
        List<LLResultTypes.FiducialResult> fids = r.getFiducialResults();
        if (fids == null || fids.isEmpty()) { lastReject = "no AprilTags"; return; }

        double h = odom.heading();
        double cos = Math.cos(h), sin = Math.sin(h);
        double sumX = 0, sumY = 0, sumRes = 0;
        int n = 0;

        for (LLResultTypes.FiducialResult f : fids) {
            int id = f.getFiducialId();
            Cell cell = FieldConstants.cellOfTag(id);
            if (cell == null) { lastReject = "tag " + id + " is not a HIVE tag"; continue; }

            Pose3D t = f.getTargetPoseCameraSpace();   // VERIFY name in your SDK if it doesn't compile
            double cr = axis(t, CS_RIGHT_AXIS, CS_RIGHT_SIGN);   // inches right of the lens axis
            double cd = axis(t, CS_DOWN_AXIS, CS_DOWN_SIGN);     // inches below the lens axis
            double co = axis(t, CS_OUT_AXIS, CS_OUT_SIGN);       // inches out along the lens axis
            double th = Math.toRadians(CAM_PITCH_DEG);
            double fh = co * Math.cos(th) + cd * Math.sin(th);   // horizontal, along the lens direction
            double lh = -cr;                                     // horizontal, to the lens's left
            double yw = Math.toRadians(CAM_YAW_DEG);
            double fwd  = fh * Math.cos(yw) - lh * Math.sin(yw) + CAM_FWD_IN;
            double left = fh * Math.sin(yw) + lh * Math.cos(yw) + CAM_LEFT_IN;
            double up   = co * Math.sin(th) - cd * Math.cos(th) + CAM_UP_IN;
            if (rawId < 0 || id <= rawId) {
                rawId = id; rawFwd = fwd; rawLeft = left; rawUp = up;
                camRight = cr; camDown = cd; camOut = co;
                rawTx = f.getTargetXDegrees();   // VERIFY name in your SDK if it doesn't compile
            }

            if (hives.settling(FieldConstants.hiveOf(cell), nowMs)) { lastReject = "HIVE settling after flip"; continue; }

            // 1. UP or DOWN from height
            boolean looksUp = up > FieldConstants.TAG_Z_SPLIT;
            double expectZ = looksUp ? FieldConstants.TAG_Z_UP : FieldConstants.TAG_Z_DOWN;
            if (Math.abs(up - expectZ) > Z_TOL_IN) {                // height fits neither state: bad read / HIVE moving
                lastReject = String.format("tag %d height %.1f fits neither 49.8 nor 35.5", id, up);
                continue;
            }

            // 2. robot position = tag field position - (robot-frame offset rotated into field frame)
            double fx = fwd * cos - left * sin;
            double fy = fwd * sin + left * cos;
            double rx = FieldConstants.tagX(id, looksUp) - fx;
            double ry = FieldConstants.tagY(id, looksUp) - fy;

            // 3. sanity vs odometry
            double res = Math.hypot(rx - odom.x(), ry - odom.y());
            diagX = rx; diagY = ry; diagResidual = res;
            if (res > MAX_RESIDUAL_IN) {
                lastReject = String.format("tag %d: vision says (%.1f, %.1f), %.1f in from odometry", id, rx, ry, res);
                continue;
            }

            hives.observe(cell, looksUp, nowMs);
            sumX += rx; sumY += ry; sumRes += res; n++;
        }

        if (n == 0) return;
        lastReject = "none (accepted)";
        lastTagsUsed = n;
        lastResidual = sumRes / n;
        visionX = sumX / n;
        visionY = sumY / n;

        if (!applyCorrections) return;
        if (speed > MAX_SPEED_IN_PER_S || turnRate > MAX_TURN_RAD_PER_S) return;

        double nx = odom.x() + BLEND * (sumX / n - odom.x());
        double ny = odom.y() + BLEND * (sumY / n - odom.y());
        follower.setPose(new Pose(nx, ny, h));
        lastApplied = true;
    }

    /**
     * START-POSE HELPER: with the robot sitting still at a TAPE-MEASURED x, y (follower frame),
     * estimate its heading from the visible HIVE tags. Use this instead of trusting a wall that
     * isn't square. Returns NaN if no usable tag. Averages all visible tags.
     */
    public double estimateHeading(double x0, double y0) {
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid()) return Double.NaN;
        List<LLResultTypes.FiducialResult> fids = r.getFiducialResults();
        if (fids == null) return Double.NaN;
        double sx = 0, sy = 0; int n = 0;
        double th = Math.toRadians(CAM_PITCH_DEG);
        for (LLResultTypes.FiducialResult f : fids) {
            int id = f.getFiducialId();
            if (FieldConstants.cellOfTag(id) == null) continue;
            Pose3D t = f.getTargetPoseCameraSpace();
            double cr = axis(t, CS_RIGHT_AXIS, CS_RIGHT_SIGN);
            double cd = axis(t, CS_DOWN_AXIS, CS_DOWN_SIGN);
            double co = axis(t, CS_OUT_AXIS, CS_OUT_SIGN);
            double fh = co * Math.cos(th) + cd * Math.sin(th);   // horizontal, along the lens direction
            double lh = -cr;                                     // horizontal, to the lens's left
            double yw = Math.toRadians(CAM_YAW_DEG);
            double fwd  = fh * Math.cos(yw) - lh * Math.sin(yw) + CAM_FWD_IN;
            double left = fh * Math.sin(yw) + lh * Math.cos(yw) + CAM_LEFT_IN;
            double up   = co * Math.sin(th) - cd * Math.cos(th) + CAM_UP_IN;
            boolean looksUp = up > FieldConstants.TAG_Z_SPLIT;
            double expectZ = looksUp ? FieldConstants.TAG_Z_UP : FieldConstants.TAG_Z_DOWN;
            if (Math.abs(up - expectZ) > Z_TOL_IN) continue;
            double bearingField = Math.atan2(FieldConstants.tagY(id, looksUp) - y0, FieldConstants.tagX(id, looksUp) - x0);
            double bearingRobot = Math.atan2(left, fwd);
            double h = bearingField - bearingRobot;
            sx += Math.cos(h); sy += Math.sin(h); n++;
        }
        return n == 0 ? Double.NaN : Math.atan2(sy, sx);
    }
}
