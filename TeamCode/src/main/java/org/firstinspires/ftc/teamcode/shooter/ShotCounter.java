package org.firstinspires.ftc.teamcode.shooter;

/**
 * Notices each shot: the wheel was READY, and then its speed suddenly drops, because a pollen went through.
 *
 *   if (shots.shotJustLeft(shooter)) count++;   // EVERY loop while shooting, after shooter.update()
 */
public class ShotCounter {
    /** A speed drop bigger than this (ticks/s) counts as one shot. */
    public static double SHOT_DIP_TPS = 120;

    private boolean armed = false;   // the wheel has been READY since the last shot

    /** Call when you start shooting. */
    public void reset() { armed = false; }

    public boolean shotJustLeft(Shooter shooter) {
        if (shooter.isReady()) {
            armed = true;
            return false;
        }
        double drop = shooter.controller.getTarget() - shooter.getVelocityTps();
        if (!armed || drop <= SHOT_DIP_TPS) return false;
        armed = false;
        return true;
    }
}
