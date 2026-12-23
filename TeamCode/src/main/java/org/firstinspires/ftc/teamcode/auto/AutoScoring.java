package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.shooter.Intake;
import org.firstinspires.ftc.teamcode.shooter.Shooter;
import org.firstinspires.ftc.teamcode.shooter.ShooterConstants;
import org.firstinspires.ftc.teamcode.shooter.Transfer;

/**
 * Shooter + intake + transfer for AUTONOMOUS.
 *
 * Every method here returns right away (nothing waits or sleeps), so Pedro
 * can keep driving while the shooter spins up or the intake runs.
 *
 * HOW TO USE IN AUTO:
 *   1. Create it once in init:        scoring = new AutoScoring(hardwareMap);
 *   2. Call update() EVERY loop,      scoring.update();   (before follower.update())
 *   3. Start actions with the methods below, and use the "is..." methods to
 *      know when to move on to the next step.
 *
 *   Example sequence:
 *     scoring.spinUpFar();            // start the flywheel while driving
 *     ... drive to the shooting spot ...
 *     wait until scoring.isShooterReady()
 *     scoring.shoot(3);               // fire 3 scoring elements
 *     wait until scoring.isDoneShooting()
 *     scoring.startIntake();          // collect while driving to the next spot
 *     ... drive ...
 *     scoring.stopIntake();
 */
public class AutoScoring {
    /**
     * If the wheel sits READY this long with no shot while shooting, the
     * robot is probably empty, so shooting counts as done. Stops Auto from
     * getting stuck forever when the robot runs out of scoring elements.
     * Time spent spinning up or recovering after a shot doesn't count.
     */
    public static double NO_SHOT_TIMEOUT_SEC = 1.5;

    /** A speed drop bigger than this (ticks/s) counts as one shot. */
    public static double SHOT_DIP_TPS = 120;

    private final Shooter shooter;
    private final Intake intake;
    private final Transfer transfer;

    private boolean intaking = false;
    private boolean shooting = false;
    private boolean intakeWhileShooting = false;
    private int shotsWanted = 0;
    private int shotsFired = 0;
    private boolean armed = false;
    private final ElapsedTime sinceLastShot = new ElapsedTime();

    public AutoScoring(HardwareMap hardwareMap) {
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
    }

    // ---------------- Shooter ----------------

    /** Start spinning the flywheel to the FAR speed. Returns right away. */
    public void spinUpFar() { shooter.setTargetTps(ShooterConstants.TARGET_FAR); }

    /** Start spinning the flywheel to the NEAR speed. Returns right away. */
    public void spinUpNear() { shooter.setTargetTps(ShooterConstants.TARGET_NEAR); }

    /** Start spinning the flywheel to any speed (ticks/s). Returns right away. */
    public void spinUp(double ticksPerSecond) { shooter.setTargetTps(ticksPerSecond); }

    /** Stop the flywheel (it coasts down). */
    public void stopShooter() { shooter.stop(); shooting = false; }

    /** True when the flywheel is at speed and a shot would be consistent. */
    public boolean isShooterReady() { return shooter.isReady(); }

    /**
     * Fire this many scoring elements. The transfer only feeds when the wheel
     * is READY, so each shot leaves at the same speed. The flywheel must
     * already be spinning (spinUpFar / spinUpNear). Returns right away.
     */
    public void shoot(int count) {
        shoot(count, false);
    }

    /**
     * Same as shoot(count), but with runIntake = true the intake also runs
     * while shooting, to push scoring elements up to the transfer. Use this
     * for preloads that sit in the intake. The intake stops again when the
     * shooting is done (unless startIntake() was already on).
     */
    public void shoot(int count, boolean runIntake) {
        intakeWhileShooting = runIntake;
        shooting = true;
        shotsWanted = count;
        shotsFired = 0;
        armed = false;
        sinceLastShot.reset();
    }

    /** True when the requested shots have been fired, or the robot ran out. */
    public boolean isDoneShooting() { return !shooting; }

    public int getShotsFired() { return shotsFired; }

    // ---------------- Intake ----------------

    /** Start the intake. It keeps running until stopIntake(). Returns right away. */
    public void startIntake() { intaking = true; }

    public void stopIntake() { intaking = false; }

    /** Stop everything (end of Auto). */
    public void stopAll() {
        intaking = false;
        shooting = false;
        shooter.stop();
        update();
    }

    // ---------------- Call every loop ----------------

    /** Call EVERY loop, before follower.update(). Runs the shooter, intake and transfer. */
    public void update() {
        shooter.update();

        boolean intakeOn = intaking || (shooting && intakeWhileShooting);
        if (intakeOn) intake.in();
        else intake.stop();
        intake.update();

        // Count shots: wheel READY, then a big speed drop = one scoring element went through.
        if (shooting) {
            double target = shooter.controller.getTarget();
            double drop = target - shooter.getVelocityTps();
            if (shooter.isReady()) {
                armed = true;
            } else {
                // Not ready (spinning up, or recovering from a shot): don't
                // count this time toward the "ran out" timeout.
                sinceLastShot.reset();
                if (armed && drop > SHOT_DIP_TPS) {
                    armed = false;
                    shotsFired++;
                }
            }
            if (shotsFired >= shotsWanted || sinceLastShot.seconds() > NO_SHOT_TIMEOUT_SEC) {
                shooting = false;
            }
        }

        transfer.requestFeed(shooting);
        transfer.update(shooter, intakeOn);
    }

    // ---------------- For telemetry ----------------

    public double getShooterVelocity() { return shooter.getVelocityTps(); }
    public double getShooterTarget() { return shooter.controller.getTarget(); }
    public double getBatteryVolts() { return shooter.getBatteryVolts(); }
    public String getTransferState() { return String.valueOf(transfer.getState()); }
}
