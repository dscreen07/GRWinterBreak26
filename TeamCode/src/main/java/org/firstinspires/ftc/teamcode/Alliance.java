package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants.Hive;

/**
 * Which alliance the robot is on. Picked with X on the Driver Hub during INIT
 * (Auto, TeleOp, or the Aim Test). No redeploy needed.
 *
 * "current" is static, so it keeps its value from one OpMode to the next
 * (for example, from Auto into TeleOp) as long as the robot app isn't restarted.
 *
 * The turret aims at this alliance's HIVE.
 */
public enum Alliance {
    RED, BLUE;

    public static Alliance current = RED;

    public Alliance other() { return this == RED ? BLUE : RED; }

    /** The HIVE this alliance scores in. */
    public Hive hive() { return this == RED ? Hive.RED : Hive.BLUE; }
}
