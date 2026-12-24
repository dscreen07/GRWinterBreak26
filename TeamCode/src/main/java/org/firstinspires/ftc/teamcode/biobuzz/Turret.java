package org.firstinspires.ftc.teamcode.biobuzz;

import com.pedropathing.math.Pose;   // Pedro 3.x

/**
 * Field-relative aim math. Hardware-independent: works with ServoTurretActuator (test bot)
 * or MotorTurretActuator (comp bot).
 * Aim point = opening center of the alliance's UP CELL (from HiveTracker), NOT the tags.
 */
public class Turret {
    /** Turret pivot offset from robot center, robot frame, inches (+x forward, +y left). DIFFERENT PER BOT. */
    public static double TURRET_OFF_X = 1.539, TURRET_OFF_Y = -0.118;   // comp bot: 119T pulley center 8.763 in from front, 6.012 in from left edge

    private final TurretActuator act;

    public double targetAngle = 0;   // telemetry

    public Turret(TurretActuator actuator) { this.act = actuator; }

    /** Where the turret points now, -180..+180 degrees (in radians), even after many full turns. */
    public double currentAngle() { return wrap(act.angle()); }

    /** How far the turret still has to turn (degrees, + = left), the shortest way. Near 0 = on target. */
    public double aimErrorDeg() { return Math.toDegrees(wrap(targetAngle - act.angle())); }

    /** Call every loop. headingRate = follower.velocity().omega (rad/s, CCW+). */
    public void aim(Pose robot, double headingRate, double targetX, double targetY) {
        double h = robot.heading();

        // Turret pivot in field frame
        double px = robot.x() + TURRET_OFF_X * Math.cos(h) - TURRET_OFF_Y * Math.sin(h);
        double py = robot.y() + TURRET_OFF_X * Math.sin(h) + TURRET_OFF_Y * Math.cos(h);

        double fieldAngle = Math.atan2(targetY - py, targetX - px);
        targetAngle = wrap(fieldAngle - h);
        act.setAngle(targetAngle, headingRate);
    }

    /** The same angle, written between -180 and +180 degrees (in radians). */
    static double wrap(double a) { return Math.atan2(Math.sin(a), Math.cos(a)); }
}
