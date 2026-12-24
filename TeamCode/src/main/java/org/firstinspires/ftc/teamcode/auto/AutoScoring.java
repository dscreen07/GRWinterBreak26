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

    // ---- Never hold more than 4 (rule G407) ----
    /**
     * How long one pollen takes to roll past sensor B with the intake on. Two pollen that touch look like one long
     * one to B, so if B stays blocked longer than this, another pollen is counted. If you're not sure, go SHORTER:
     * the robot may then stop with 3, but too long lets a 5th in. >>> Placeholder: measure on v2.
     */
    public static double POLLEN_PASS_SEC = 0.12;
    /**
     * Once full, run the intake backward this long. A 5th pollen right behind the 4th rolls back out, and no sensor
     * can see it there, so this happens every time. Long enough to push out a 5th, short enough to keep the 4th.
     * >>> Placeholder: measure on v2.
     */
    public static double PUSH_OUT_SEC = 0.30;

    private final Shooter shooter;
    private final Intake intake;
    private final Transfer transfer;
    private final PollenSensors sensors;

    private boolean intaking = false;
    private int counted = 0;                 // pollen in the robot, counted at sensor B
    private boolean wasBlocked = false;      // sensor B, last loop
    private boolean stoppedAtFour = false;   // the 4th is at B: intake stopped, making sure it stays there
    private boolean full = false;
    private boolean pushingOut = false;      // intake running backward, in case a 5th got in
    private boolean ranEmpty = true;         // did the last shooting end because the robot was empty?
    private final ElapsedTime sinceCounted = new ElapsedTime(), sinceStopped = new ElapsedTime(),
            sincePushOut = new ElapsedTime();
    private boolean shooting = false;
    private boolean intakeWhileShooting = false;
    private boolean untilEmpty = false;      // stop when sensor A says the robot is empty
    private double clearWhileFeeding = 0;    // seconds
    private final ElapsedTime loopTimer = new ElapsedTime();
    private int shotsWanted = 0;
    private int shotsFired = 0;
    private boolean armed = false;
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
        armed = false;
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
        if (intaking) return;
        intaking = true;
        stoppedAtFour = false;
        // What's still in the robot? If shooting was cut short, count the ones that weren't shot.
        counted = sensors.hasPollen() ? 1 : 0;
        if (!ranEmpty) counted = Math.max(counted, shotsWanted - shotsFired);
        wasBlocked = sensors.isBBlocked();
        full = sensors.working() && (wasBlocked || counted >= PollenSensors.CAPACITY);
        if (full) intaking = false;   // no room: don't start at all
    }

    public void stopIntake() { intaking = false; }

    /**
     * Never hold more than 4 pollen (rule G407). Runs every loop while the intake is on:
     *   1. Count each pollen that reaches sensor B.
     *   2. The 4th one: stop the intake right away.
     *   3. B clears again soon? It was only passing through, so start again.
     *   4. B stays blocked: full. Push out a 5th, in case one was right behind.
     * The first three don't stop the intake: they would sit at B, with nothing to push them further in.
     */
    private void countPollen() {
        boolean blocked = sensors.isBBlocked();
        if (!stoppedAtFour) {
            if (blocked && (!wasBlocked || sinceCounted.seconds() >= POLLEN_PASS_SEC)) {
                counted++;
                sinceCounted.reset();
            }
            if (blocked && counted >= PollenSensors.CAPACITY) {
                stoppedAtFour = true;
                sinceStopped.reset();
            }
        } else if (!blocked) {
            stoppedAtFour = false;
            counted = PollenSensors.CAPACITY - 1;
        } else if (sinceStopped.seconds() >= PollenSensors.FULL_CONFIRM_SEC) {
            full = true;
            intaking = false;
            pushingOut = true;
            sincePushOut.reset();
        }
        wasBlocked = blocked;
    }

    /** Stop everything (end of Auto). */
    public void stopAll() {
        intaking = false;
        shooting = false;
        pushingOut = false;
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
    public boolean isFull() { return sensors.working() && full; }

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

        if (sensors.working() && intaking) countPollen();
        if (sincePushOut.seconds() >= PUSH_OUT_SEC) pushingOut = false;

        boolean intakeOn = !pushingOut && ((intaking && !stoppedAtFour) || (shooting && intakeWhileShooting));
        if (pushingOut) intake.reverse();
        else if (intakeOn) intake.in();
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
                    onePollenLeft();
                }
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
