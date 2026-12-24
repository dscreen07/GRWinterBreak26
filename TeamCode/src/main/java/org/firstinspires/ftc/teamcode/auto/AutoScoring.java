package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.shooter.Intake;
import org.firstinspires.ftc.teamcode.shooter.Shooter;
import org.firstinspires.ftc.teamcode.shooter.ShooterConstants;
import org.firstinspires.ftc.teamcode.shooter.ShotCounter;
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

    /**
     * shootUntilEmpty() stops when sensor A has been clear for this much FEEDING time. Waiting for the wheel
     * doesn't count. It must be longer than BOTH: the gap between two pollen, and the time a pollen takes to
     * get from A to the flywheel (or the last one stays inside). >>> Placeholder: measure on v2.
     */
    public static double EMPTY_CONFIRM_SEC = 0.5;

    /**
     * When feeding one at a time: if the transfer feeds this long and no shot is noticed, assume one pollen left
     * anyway. Otherwise a missed shot would let a second one through.
     */
    public static double ONE_FEED_LIMIT_SEC = 1.0;

    private final Shooter shooter;
    private final Intake intake;
    private final Transfer transfer;
    private final PollenSensors sensors;
    private final PollenCounter counter;             // never more than 4 pollen (rule G407)
    private final ShotCounter shots = new ShotCounter();

    private boolean ranEmpty = true;         // did the last shooting end because the robot was empty?
    private boolean shooting = false;
    private boolean intakeWhileShooting = false;
    private boolean untilEmpty = false;      // stop when sensor A says the robot is empty
    private double clearWhileFeeding = 0;    // seconds
    private final ElapsedTime loopTimer = new ElapsedTime();
    private int shotsWanted = 0;
    private int shotsFired = 0;
    private boolean feedAllowed = true;      // set every loop by setFeeding()
    private boolean oneAtATime = false;
    private double oneFeedSec = 0;           // feeding time since the last pollen left
    private int pollenFired = 0;             // since START, never reset
    private final ElapsedTime sinceLastShot = new ElapsedTime();

    public AutoScoring(HardwareMap hardwareMap) {
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        sensors = new PollenSensors(hardwareMap);
        counter = new PollenCounter(sensors);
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
        untilEmpty = false;
        clearWhileFeeding = 0;
        shooting = true;
        shotsWanted = count;
        shotsFired = 0;
        ranEmpty = false;
        shots.reset();
        sinceLastShot.reset();
    }

    /**
     * Shoot until sensor A says the robot is empty. Returns right away.
     * Backup 1: NO_SHOT_TIMEOUT_SEC, in case A gets stuck.
     * Backup 2: the shot counter. If the sensors aren't working, this is exactly shoot(count, runIntake).
     */
    public void shootUntilEmpty(int count, boolean runIntake) {
        shoot(count, runIntake);
        untilEmpty = true;
    }

    /** True when the requested shots have been fired, or the robot ran out. */
    public boolean isDoneShooting() { return !shooting; }

    public int getShotsFired() { return shotsFired; }

    // ---------------- Intake ----------------

    /**
     * Start the intake. It runs until stopIntake(), or until 4 pollen are in. After that it stays off until you
     * call startIntake() again. Returns right away.
     */
    public void startIntake() {
        // What's still in the robot? If shooting was cut short, count the ones that weren't shot.
        counter.start(ranEmpty ? 0 : shotsWanted - shotsFired);
    }

    public void stopIntake() { counter.stop(); }

    /** Stop everything (end of Auto). */
    public void stopAll() {
        counter.stopAll();
        shooting = false;
        shooter.stop();
        update();
    }

    // ---------------- Tipping (see TipGuard) ----------------

    /** Call every loop. allowed = the transfer may feed. oneAtATime = close it again after every pollen. */
    public void setFeeding(boolean allowed, boolean oneAtATime) {
        feedAllowed = allowed;
        this.oneAtATime = oneAtATime;
    }

    /** How many pollen left the robot since START. */
    public int getPollenFired() { return pollenFired; }

    private void onePollenLeft() {
        pollenFired++;
        oneFeedSec = 0;
        if (oneAtATime) feedAllowed = false;   // right now: don't wait for the next loop
    }

    // ---------------- Pollen sensors ----------------

    /** For INIT: read the pollen sensors for the screen. Only reads, so nothing moves. */
    public void readSensorsInInit() {
        if (!PollenSensors.SENSORS_INSTALLED) return;
        shooter.readOnly();   // clears the bulk cache, so the readings are new
        sensors.update();
    }

    /** True once 4 pollen are in, until the next startIntake(). Always false if the sensors aren't working. */
    public boolean isFull() { return counter.isFull(); }

    /** False = not installed or not trusted, so Auto counts shots instead. */
    public boolean sensorsWorking() { return sensors.working(); }

    /** False only when the sensors are sure there's nothing to shoot. */
    public boolean mayHavePollen() { return !sensors.working() || sensors.hasPollen(); }

    /** Call once at START: if a sensor can't see the preloads, Auto uses timing instead. */
    public void checkPreloads(int preloaded) { sensors.checkPreloads(preloaded); }

    // ---------------- Call every loop ----------------

    /** Call EVERY loop, before follower.update(). Runs the shooter, intake and transfer. */
    public void update() {
        shooter.update();
        sensors.update();
        double dt = loopTimer.seconds();
        loopTimer.reset();

        counter.update();

        boolean pushingOut = counter.isPushingOut();
        boolean intakeOn = !pushingOut && (counter.mayIntake() || (shooting && intakeWhileShooting));
        if (pushingOut) intake.reverse();
        else if (intakeOn) intake.in();
        else intake.stop();
        intake.update();

        // Count shots: wheel READY, then a big speed drop = one scoring element went through.
        if (shooting) {
            // Not ready (spinning up, or recovering from a shot): don't
            // count this time toward the "ran out" timeout.
            if (!shooter.isReady()) sinceLastShot.reset();
            if (shots.shotJustLeft(shooter)) {
                shotsFired++;
                onePollenLeft();
            }
            if (oneAtATime && transfer.getState() == Transfer.State.FEEDING) {
                oneFeedSec += dt;
                if (oneFeedSec > ONE_FEED_LIMIT_SEC) onePollenLeft();
            }
            if (!feedAllowed) sinceLastShot.reset();   // waiting on purpose isn't "ran out"

            boolean done = shotsFired >= shotsWanted;
            if (untilEmpty && sensors.working()) {
                // Only count time while the transfer feeds: between shots it stops, and A can be clear.
                if (sensors.hasPollen()) clearWhileFeeding = 0;
                else if (transfer.getState() == Transfer.State.FEEDING) clearWhileFeeding += dt;
                // The shot counter isn't used here: it can be wrong, and a pollen can sit between A and the
                // flywheel, where no sensor sees it.
                done = clearWhileFeeding >= EMPTY_CONFIRM_SEC;
            }
            if (done || sinceLastShot.seconds() > NO_SHOT_TIMEOUT_SEC) {
                shooting = false;
                ranEmpty = true;
            }
        }

        transfer.requestFeed(shooting && feedAllowed);
        transfer.update(shooter, intakeOn);
    }

    // ---------------- For telemetry ----------------

    public double getShooterVelocity() { return shooter.getVelocityTps(); }
    public double getShooterTarget() { return shooter.controller.getTarget(); }
    public double getBatteryVolts() { return shooter.getBatteryVolts(); }
    public String getSensorStatus() { return sensors.status(); }
    public String getTransferState() { return String.valueOf(transfer.getState()); }
}
