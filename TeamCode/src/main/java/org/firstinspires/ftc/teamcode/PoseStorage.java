package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;   // Pedro 3.x

/**
 * Hands the robot's position from Auto to TeleOp.
 *
 * Auto saves the pose every loop. When TeleOp starts, it continues from there,
 * so the turret knows where the robot is without being told again.
 *
 * Static = it survives from one OpMode to the next, until the robot app restarts.
 * null = Auto hasn't run since the app started (for example, TeleOp practice).
 *
 * Confirming commit to repo
 */
public final class PoseStorage {
    private PoseStorage() {}

    public static Pose pose = null;
}
