package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants;

/**
 * Checks a path BEFORE the robot drives it: would any part of the robot touch the hive zone or cross
 * the midline? This is only math. Nothing here can move the robot, so it's safe to use during INIT.
 *
 * How it works: walk along the path in tiny steps. At each step, use the heading the path has there to
 * find the robot's four corners, then compare them with the hive zone and the midline.
 *
 * It checks the PLANNED path. A bump can still push the robot off it: that's what the margin is for.
 */
public final class PathSafety {
    private PathSafety() {}

    // ---------------- Robot size ----------------
    // >>> ESTIMATES: measure on v2 (include bumpers, intake and flower arms down).
    public static double ROBOT_WIDTH_IN = 14.0;    // left to right
    public static double ROBOT_LENGTH_IN = 15.0;   // front to back
    /** Top of the turret. The hive zone was checked for this height. >>> Check on v2 once the turret is mounted. */
    public static double ROBOT_HEIGHT_IN = 13.0;

    // Pedro's x, y is the odometry point, which is NOT the middle of the robot.
    // >>> From v1: measure again on v2.
    public static double POINT_TO_FRONT_IN = 10.302;
    public static double POINT_TO_LEFT_IN = 5.894;

    /**
     * How far the flower arms stick out past the frame when they're down. Only used where the arms are down.
     * >>> Measure on v2. It's added on every side until you know which side the arms are on.
     */
    public static double FLOWER_ARM_REACH_IN = 0.0;

    // ---------------- Rules ----------------
    /** Extra space to keep from the hive zone and the midline, because the robot never drives a path perfectly. */
    public static double PATH_MARGIN_IN = 3.0;

    // Biggest step between two checked spots. Small, so nothing slips through between them.
    private static final double MAX_STEP_IN = 0.5;
    private static final double MAX_TURN_STEP = Math.toRadians(2);
    private static final int MAX_STEPS = 8192;

    /**
     * Checks every spot along a path.
     * Returns null if it's safe, or a message for the Driver Hub: which path, which rule, and where.
     */
    public static String check(String name, Path path, Alliance side, boolean armsDown) {
        int steps = stepsFor(path);
        for (int i = 0; i <= steps; i++) {
            Pose p = path.get((double) i / steps);
            String problem = problemAt(p, side, armsDown, PATH_MARGIN_IN);
            if (problem != null) {
                return String.format("%s, %s at (%.0f, %.0f)", name, problem, p.x(), p.y());
            }
        }
        return null;
    }

    /**
     * Checks a path that starts where the robot REALLY is, just before driving it. After a bump, the robot may
     * already be inside the margin, and check() would never let it leave. So here a path may start too close, but
     * it must move away: never closer than before, and with the full margin back within LEAVE_IN.
     */
    public static String checkFromHere(String name, Path path, Alliance side, boolean armsDown) {
        int steps = stepsFor(path);
        double best = 0, driven = 0;
        Pose last = path.get(0);
        for (int i = 0; i <= steps; i++) {
            Pose p = path.get((double) i / steps);
            driven += Math.hypot(p.x() - last.x(), p.y() - last.y());
            last = p;
            double space = clearance(p, side, armsDown);
            boolean full = space >= PATH_MARGIN_IN;
            boolean leaving = space > 0 && space > best - 0.05 && driven < LEAVE_IN && i < steps;
            if (!full && !leaving) {
                return String.format("%s, %s at (%.0f, %.0f)", name,
                        problemAt(p, side, armsDown, PATH_MARGIN_IN), p.x(), p.y());
            }
            best = Math.max(best, space);
        }
        return null;
    }

    /** The robot must have its full margin back after driving this far. */
    public static double LEAVE_IN = 12.0;

    /** Inches between the robot and the hive zone or midline, whichever is closer. Stops counting at PATH_MARGIN_IN. */
    public static double clearance(Pose p, Alliance side, boolean armsDown) {
        if (problemAt(p, side, armsDown, PATH_MARGIN_IN) == null) return PATH_MARGIN_IN;
        if (problemAt(p, side, armsDown, 0) != null) return 0;
        // Halve the gap again and again until it's exact enough.
        double safe = 0, unsafe = PATH_MARGIN_IN;
        for (int i = 0; i < 10; i++) {
            double middle = (safe + unsafe) / 2;
            if (problemAt(p, side, armsDown, middle) == null) safe = middle; else unsafe = middle;
        }
        return safe;
    }

    /**
     * Does the robot's outline go past a wall anywhere on the path? This is only a WARNING: the path can
     * still be driven, because pickups touch the wall on purpose. No margin is added, for the same reason.
     * Returns null if it stays inside, or a message with the WORST spot: which path, how far, and where.
     */
    public static String wallWarning(String name, Path path, boolean armsDown) {
        double worst = 0;
        String message = null;
        int steps = stepsFor(path);
        for (int i = 0; i <= steps; i++) {
            Pose p = path.get((double) i / steps);
            for (double[] c : corners(p, armsDown)) {
                double[] past = {-c[0], c[0] - FieldConstants.FIELD_SIZE_IN, -c[1], c[1] - FieldConstants.FIELD_SIZE_IN};
                for (int wall = 0; wall < 4; wall++) {
                    if (past[wall] > worst) {
                        worst = past[wall];
                        message = String.format("%s, %.1f in past the %s wall at (%.0f, %.0f)",
                                name, worst, WALLS[wall], p.x(), p.y());
                    }
                }
            }
        }
        return message;
    }

    private static final String[] WALLS = {"red", "blue", "audience", "far"};

    /** Checks the robot at ONE spot. Returns null if it's safe, or which rule it breaks. */
    public static String problemAt(Pose p, Alliance side, boolean armsDown, double margin) {
        // A pose that isn't a real number can't be checked, so never call it safe.
        if (!Double.isFinite(p.x()) || !Double.isFinite(p.y()) || !Double.isFinite(p.heading())) {
            return "position unknown";
        }
        double[][] corners = corners(p, armsDown);

        // Midline: red stays below it (smaller x), blue stays above it.
        double midline = FieldConstants.OFFSET_X;
        for (double[] c : corners) {
            boolean over = side == Alliance.RED ? c[0] + margin > midline : c[0] - margin < midline;
            if (over) return "crosses the midline";
        }
        if (touchesHive(corners, p.heading(), margin)) return "hits the hive zone";
        return null;
    }

    /**
     * Is any part of the robot inside your alliance's loading zone (tape included)? That's all PARK needs (manual 10.5.4).
     * insideBy: how many inches past the edge it must reach.
     */
    public static boolean isInLoadingZone(Pose p, Alliance side, double insideBy) {
        double[] z = FieldConstants.RED_LOADING_ZONE;
        double x1 = z[0], y1 = z[1], x2 = z[2], y2 = z[3];
        if (side == Alliance.BLUE) {   // the opposite corner of the field, against the blue wall
            x1 = 2 * FieldConstants.OFFSET_X - z[2];
            x2 = 2 * FieldConstants.OFFSET_X - z[0];
            y1 = 2 * FieldConstants.OFFSET_Y - z[3];
            y2 = 2 * FieldConstants.OFFSET_Y - z[1];
        }
        if (side == Alliance.RED) x2 -= insideBy;   // the edge you drive in over
        else x1 += insideBy;
        return overlaps(corners(p, false), p.heading(), x1, y1 + insideBy, x2, y2 - insideBy);
    }

    /** The robot's four corners on the field: front left, front right, back right, back left. */
    static double[][] corners(Pose p, boolean armsDown) {
        double extra = armsDown ? FLOWER_ARM_REACH_IN : 0;
        double front = POINT_TO_FRONT_IN + extra;
        double back = -(ROBOT_LENGTH_IN - POINT_TO_FRONT_IN) - extra;
        double left = POINT_TO_LEFT_IN + extra;
        double right = -(ROBOT_WIDTH_IN - POINT_TO_LEFT_IN) - extra;
        double[][] onRobot = {{front, left}, {front, right}, {back, right}, {back, left}};

        double cos = Math.cos(p.heading()), sin = Math.sin(p.heading());
        double[][] onField = new double[4][];
        for (int i = 0; i < 4; i++) {
            double f = onRobot[i][0], l = onRobot[i][1];
            onField[i] = new double[]{p.x() + f * cos - l * sin, p.y() + f * sin + l * cos};
        }
        return onField;
    }

    /**
     * Does the robot's outline overlap the hive zone (plus the margin)?
     * Checking only the robot's corners would miss a HIVE corner poking into the robot's side.
     * Instead: look at both shapes from four directions (the field's x and y, the robot's front and side).
     * If there's a gap between them from any direction, they don't touch.
     */
    private static boolean touchesHive(double[][] robot, double heading, double margin) {
        double x1 = FieldConstants.hiveMinX() - margin, x2 = FieldConstants.hiveMaxX() + margin;
        double y1 = FieldConstants.hiveMinY() - margin, y2 = FieldConstants.hiveMaxY() + margin;
        return overlaps(robot, heading, x1, y1, x2, y2);
    }

    /** Does the robot's outline overlap a box on the field? */
    private static boolean overlaps(double[][] robot, double heading, double x1, double y1, double x2, double y2) {
        double[][] box = {{x1, y1}, {x2, y1}, {x2, y2}, {x1, y2}};

        double cos = Math.cos(heading), sin = Math.sin(heading);
        double[][] directions = {{1, 0}, {0, 1}, {cos, sin}, {-sin, cos}};
        for (double[] d : directions) {
            double[] r = range(robot, d), h = range(box, d);
            if (r[1] < h[0] || h[1] < r[0]) return false;   // found a gap
        }
        return true;
    }

    /** How far a shape reaches along one direction: {smallest, biggest}. */
    private static double[] range(double[][] shape, double[] d) {
        double min = Double.POSITIVE_INFINITY, max = Double.NEGATIVE_INFINITY;
        for (double[] c : shape) {
            double along = c[0] * d[0] + c[1] * d[1];
            min = Math.min(min, along);
            max = Math.max(max, along);
        }
        return new double[]{min, max};
    }

    /** How many steps to use: more and more until they're all small enough. */
    private static int stepsFor(Path path) {
        int steps = 64;
        while (steps < MAX_STEPS && !stepsAreSmall(path, steps)) steps *= 2;
        return steps;
    }

    private static boolean stepsAreSmall(Path path, int steps) {
        Pose last = path.get(0);
        for (int i = 1; i <= steps; i++) {
            Pose p = path.get((double) i / steps);
            double turn = Math.abs(Math.IEEEremainder(p.heading() - last.heading(), 2 * Math.PI));
            if (Math.hypot(p.x() - last.x(), p.y() - last.y()) > MAX_STEP_IN || turn > MAX_TURN_STEP) return false;
            last = p;
        }
        return true;
    }
}
