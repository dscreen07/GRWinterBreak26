package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;   // Pedro 3.x

import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants.Cell;

/**
 * Hands the robot's position from Auto to TeleOp, and what Auto knew about the hives.
 *
 * Auto saves the pose every loop. When TeleOp starts, it continues from there,
 * so the turret knows where the robot is without being told again. The hive may have
 * tipped during Auto, so TeleOp also needs to know which cells are up.
 *
 * Static = it survives from one OpMode to the next, until the robot app restarts.
 * null = Auto hasn't run since the app started (for example, TeleOp practice).
 *
 * Confirming commit to repo
 */
public final class PoseStorage {
    private PoseStorage() {}

    public static Pose pose = null;

    // Only used when pose isn't null. The camera (or X and B) corrects them during TeleOp.
    public static Cell redUp = null, blueUp = null;   // which cell of each hive is up
    public static double cellGrams = 0;               // estimated weight in your cell that's up (see TipGuard)
}
