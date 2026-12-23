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
    public boolean clamped = false;  // telemetry: true = target out of range, chassis must turn

    public Turret(TurretActuator actuator) { this.act = actuator; }

    public double currentAngle() { return act.angle(); }

    /** Call every loop. headingRate = follower.velocity().omega (rad/s, CCW+). */
    public void aim(Pose robot, double headingRate, double targetX, double targetY) {
        double h = robot.heading();

        // Turret pivot in field frame
        double px = robot.x() + TURRET_OFF_X * Math.cos(h) - TURRET_OFF_Y * Math.sin(h);
        double py = robot.y() + TURRET_OFF_X * Math.sin(h) + TURRET_OFF_Y * Math.cos(h);

        double fieldAngle = Math.atan2(targetY - py, targetX - px);
        targetAngle = chooseInRange(wrap(fieldAngle - h), act.angle());
        act.setAngle(targetAngle, headingRate);
    }

    /** Among angle, angle±2pi, pick the one inside limits closest to current; else clamp. */
    private double chooseInRange(double a, double current) {
        double lo = act.minAngle(), hi = act.maxAngle();
        double best = Double.NaN, bestDist = Double.MAX_VALUE;
        for (int k = -1; k <= 1; k++) {
            double c = a + k * 2 * Math.PI;
            if (c >= lo && c <= hi && Math.abs(c - current) < bestDist) { best = c; bestDist = Math.abs(c - current); }
        }
        clamped = Double.isNaN(best);
        return clamped ? Math.max(lo, Math.min(hi, a)) : best;
    }

    private static double wrap(double a) { return Math.atan2(Math.sin(a), Math.cos(a)); }
}
