package org.firstinspires.ftc.teamcode.biobuzz;

/**
 * Hardware layer for the turret. Everything above this (pose, vision, hive state, aim math)
 * is identical on the servo test bot and the motor competition bot.
 *
 * Angles are TURRET angles relative to robot forward, radians, CCW positive.
 */
public interface TurretActuator {
    /** Command a turret angle. headingRate = chassis rotation (rad/s), for feedforward if supported. */
    void setAngle(double angleRad, double headingRate);

    /** Best estimate of the actual turret angle (measured if possible, else last command). */
    double angle();

    /** Mechanical/cable limits for this build. */
    double minAngle();
    double maxAngle();
}
