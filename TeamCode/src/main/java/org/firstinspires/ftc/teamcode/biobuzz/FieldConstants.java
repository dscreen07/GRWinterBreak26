package org.firstinspires.ftc.teamcode.biobuzz;

/**
 * BIOBUZZ field geometry, from the official Onshape field CAD (measured 11-13-2026).
 *
 * SOURCE FRAME ("CAD frame"), inches:
 *   origin = field center on the tile surface, +x toward the BLUE side, +y toward the SCORING (far) side,
 *   +z up.  Red-audience corner is (-x, -y).
 *
 * The code works in the FOLLOWER frame (whatever follower.setPose() uses, e.g. the Pedro Visualizer frame).
 * CAD -> follower conversion is the ONE place to change if your frame differs: see toFollower* below.
 *
 * Derivation notes:
 *   - HIVE pivot axis: along x at (y=0, z=43.950). Tipping = 60° rotation about it (CELLs tilt ±30°).
 *   - Tag centers = reference-hole line + 2.75 in along the sticker face; x = cell centerline ±6.5, ±2.75
 *     (CM Figure 9-15). Checked: rotating measured up-cell geometry 60° reproduces the measured down cells.
 *   - Opening = area centroid of the 5 corner-curve centers, in the opening plane, CELL up.
 */
public final class FieldConstants {
    private FieldConstants() {}

    // ---------------- CAD -> follower frame ----------------
    // Pedro Visualizer: origin at the RED-AUDIENCE corner, +x toward blue, +y toward scoring, field ~141 in,
    // HIVE center at (70.5, 70.5) (checked 11-13-2026). Fine-tuned on a real field from the vision residual.
    public static double OFFSET_X = 70.5, OFFSET_Y = 70.5;
    /** Rotation CAD -> follower, degrees CCW. Use 0, 90, 180 or 270 if the Visualizer is turned. */
    public static double FRAME_ROT_DEG = 0.0;

    public static double toFollowerX(double cx, double cy) {
        double a = Math.toRadians(FRAME_ROT_DEG);
        return cx * Math.cos(a) - cy * Math.sin(a) + OFFSET_X;
    }
    public static double toFollowerY(double cx, double cy) {
        double a = Math.toRadians(FRAME_ROT_DEG);
        return cx * Math.sin(a) + cy * Math.cos(a) + OFFSET_Y;
    }

    /** The field is about 141 in on both axes (0 = the red wall and the audience wall). Real fields vary a little. */
    public static final double FIELD_SIZE_IN = 141.0;

    // ---------------- Loading zone (parking) ----------------
    /**
     * RED's loading zone: {min x, min y, max x, max y}, tape included. 11 in deep from the red wall, about 23 in wide.
     * The size is from the competition manual (9.3). The place is read from its Figures 9-3 and 9-4: between tile
     * seams 4 and 5, on the far side. >>> Check it with a tape measure on a real field.
     */
    public static final double[] RED_LOADING_ZONE = {0, 94.2, 11, 117.2};

    // ---------------- Hive zone: no part of the robot may ever be in here ----------------
    // From the competition manual (49.46-49.6 in wide, 38.85-38.95 in deep, 69.5 in tall): the larger numbers.
    // The wide side runs red to blue (x). Checked with the tags: they reach 20.9 in from the center along x,
    // which only fits inside the wide side (24.8), not the deep side (19.5).
    // Checked for a 13 in tall robot: the lowest a tag center or cell opening can swing is 22 in, so it
    // didn't need to grow. (The bottoms of the cells aren't in this file: measure them on a real hive.)
    public static final double HIVE_WIDTH_X = 49.6, HIVE_DEPTH_Y = 38.95;

    private static double hiveX(int side) { return toFollowerX(side * HIVE_WIDTH_X / 2, side * HIVE_DEPTH_Y / 2); }
    private static double hiveY(int side) { return toFollowerY(side * HIVE_WIDTH_X / 2, side * HIVE_DEPTH_Y / 2); }
    public static double hiveMinX() { return Math.min(hiveX(-1), hiveX(1)); }
    public static double hiveMaxX() { return Math.max(hiveX(-1), hiveX(1)); }
    public static double hiveMinY() { return Math.min(hiveY(-1), hiveY(1)); }
    public static double hiveMaxY() { return Math.max(hiveY(-1), hiveY(1)); }

    // ---------------- CELL identity ----------------
    public enum Hive { RED, BLUE }
    /** FAR = scoring side (+y), AUD = audience side (-y). */
    public enum Cell { RED_FAR, RED_AUD, BLUE_AUD, BLUE_FAR }

    public static Hive hiveOf(Cell c) {
        return (c == Cell.RED_FAR || c == Cell.RED_AUD) ? Hive.RED : Hive.BLUE;
    }

    /** CM 9.9: 30-33 red scoring/far, 34-37 red audience, 38-41 blue audience, 42-45 blue scoring/far. */
    public static Cell cellOfTag(int id) {
        if (id >= 30 && id <= 33) return Cell.RED_FAR;
        if (id >= 34 && id <= 37) return Cell.RED_AUD;
        if (id >= 38 && id <= 41) return Cell.BLUE_AUD;
        if (id >= 42 && id <= 45) return Cell.BLUE_FAR;
        return null;
    }

    // ---------------- AprilTag centers (CAD frame) ----------------
    /** Tag center x, index id-30. Same in both HIVE states (tipping rotates about an x-parallel axis). */
    private static final double[] TAG_X = {
            -6.242,  -9.992, -15.492, -19.242,   // 30-33 red far
           -19.242, -15.492,  -9.992,  -6.242,   // 34-37 red audience
             6.258,  10.008,  15.508,  19.258,   // 38-41 blue audience
            19.258,  15.508,  10.008,   6.258 }; // 42-45 blue far

    /** |y| of tag centers. Sign: far cells +y, audience cells -y. */
    public static final double TAG_ABS_Y_UP = 13.102, TAG_ABS_Y_DOWN = 11.614;
    /** Tag center height above tiles. ~14 in apart: this, not x/y, is how we tell UP from DOWN. */
    public static final double TAG_Z_UP = 49.795, TAG_Z_DOWN = 35.526;
    public static final double TAG_Z_SPLIT = (TAG_Z_UP + TAG_Z_DOWN) / 2;   // 42.66

    private static double tagCadY(int id, boolean up) {
        Cell c = cellOfTag(id);
        double s = (c == Cell.RED_FAR || c == Cell.BLUE_FAR) ? 1 : -1;
        return s * (up ? TAG_ABS_Y_UP : TAG_ABS_Y_DOWN);
    }
    public static double tagX(int id, boolean up) { return toFollowerX(TAG_X[id - 30], tagCadY(id, up)); }
    public static double tagY(int id, boolean up) { return toFollowerY(TAG_X[id - 30], tagCadY(id, up)); }

    // ---------------- Aim points: opening centroid with the CELL UP (CAD frame) ----------------
    // Audience vs scoring cells differ by ~0.15 in y / 0.26 in z because the top corner (P1) was measured
    // 1.03 in lower on both audience cells.TODO [DONE 11-18-2026 re-measure P1 on one audience cell; negligible for aiming.
    private static final double[][] OPENING_CAD = {
            { -12.742,  16.359, 58.530 },   // RED_FAR
            { -12.742, -16.508, 58.270 },   // RED_AUD
            {  12.758, -16.508, 58.270 },   // BLUE_AUD
            {  12.758,  16.358, 58.530 } }; // BLUE_FAR

    public static double openingX(Cell c) { double[] p = OPENING_CAD[c.ordinal()]; return toFollowerX(p[0], p[1]); }
    public static double openingY(Cell c) { double[] p = OPENING_CAD[c.ordinal()]; return toFollowerY(p[0], p[1]); }
    public static double openingZ(Cell c) { return OPENING_CAD[c.ordinal()][2]; }
}
