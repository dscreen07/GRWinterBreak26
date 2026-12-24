package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Counts pollen coming in, and says when to stop the intake: never more than 4 in the robot (rule G407).
 * It doesn't touch any motor. Whoever uses it runs the intake the way mayIntake() and isPushingOut() say.
 *
 * AUTO:   start(), update() EVERY loop after sensors.update(), stop()
 * TELEOP: the driver presses and lets go all the time, so there the count has to carry on:
 *         countFromSensors() once at START, then setWanted(trigger) and update() EVERY loop,
 *         and pollenShot() after each shot
 *
 * If the sensors aren't working, there's no count, and mayIntake() stays true until stop().
 */
public class PollenCounter {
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
    /**
     * TeleOp: when the intake starts again with a pollen still at B, that pollen is already counted. Give it this long
     * to roll forward before B counts another one. >>> Placeholder: measure on v2.
     */
    public static double ROLL_UP_SEC = 0.30;
    /** TeleOp: after a shot from 4 pollen, the longest the intake runs to bring the next one to A. */
    public static double MOVE_UP_LIMIT_SEC = 0.75;
    /**
     * TeleOp: the transfer has been feeding this long, but A is clear: a shot was missed, so correct the count.
     * It must be longer than a pollen takes from A to the flywheel. >>> Placeholder: measure on v2.
     */
    public static double MISSED_SHOT_SEC = 0.5;

    private final PollenSensors sensors;

    private boolean intaking = false;
    private int counted = 0;                 // pollen in the robot, counted at sensor B
    private boolean wasBlocked = false;      // sensor B, last loop
    private boolean stoppedAtFour = false;   // the 4th is at B: intake stopped, making sure it stays there
    private boolean full = false;
    private boolean pushingOut = false;      // intake running backward, in case a 5th got in
    private double passSec = POLLEN_PASS_SEC;   // how long B may stay blocked before it counts as another pollen
    private boolean movingUp = false;           // TeleOp: after a shot from 4, see moveUp()
    private double usedSec = 0;                 // TeleOp: intake time the pollen at B already had, before a stop
    private final ElapsedTime sinceCounted = new ElapsedTime(), sinceStopped = new ElapsedTime(),
            sincePushOut = new ElapsedTime(), sinceMovingUp = new ElapsedTime(), feedingNothing = new ElapsedTime();

    public PollenCounter(PollenSensors sensors) { this.sensors = sensors; }

    /** The intake is about to run. stillInside = how many pollen you know are in the robot (0 if you don't know). */
    public void start(int stillInside) {
        if (intaking) return;
        intaking = true;
        stoppedAtFour = false;
        counted = Math.max(sensors.hasPollen() ? 1 : 0, stillInside);
        wasBlocked = sensors.isBBlocked();
        passSec = POLLEN_PASS_SEC;
        full = sensors.working() && (wasBlocked || counted >= PollenSensors.CAPACITY);
        if (full) intaking = false;   // no room: don't start at all
    }

    public void stop() { intaking = false; }

    /** Stop pushing out too (end of Auto). */
    public void stopAll() {
        intaking = false;
        pushingOut = false;
    }

    /** Call EVERY loop, after sensors.update(). */
    public void update() {
        if (sensors.working() && intaking) {
            if (movingUp) moveUp();   // TeleOp only
            else countPollen();
        }
        if (sincePushOut.seconds() >= PUSH_OUT_SEC) pushingOut = false;
    }

    /**
     *   1. Count each pollen that reaches sensor B.
     *   2. The 4th one: stop the intake right away.
     *   3. B clears again soon? It was only passing through, so start again.
     *   4. B stays blocked: full. Push out a 5th, in case one was right behind.
     * The first three don't stop the intake: they would sit at B, with nothing to push them further in.
     */
    private void countPollen() {
        boolean blocked = sensors.isBBlocked();
        if (!stoppedAtFour) {
            if (blocked && (!wasBlocked || sinceCounted.seconds() >= passSec)) {
                counted++;
                sinceCounted.reset();
                passSec = POLLEN_PASS_SEC;
                usedSec = 0;
            }
            if (blocked && counted >= PollenSensors.CAPACITY) {
                stoppedAtFour = true;
                sinceStopped.reset();
            }
        } else if (!blocked) {
            stoppedAtFour = false;
            counted = PollenSensors.CAPACITY - 1;
        } else if (sinceStopped.seconds() >= PollenSensors.FULL_CONFIRM_SEC) {
            setFull();
        }
        wasBlocked = blocked;
    }

    private void setFull() {
        full = true;
        counted = PollenSensors.CAPACITY;
        intaking = false;
        pushingOut = true;
        sincePushOut.reset();
    }

    // ---------------- TeleOp ----------------

    /**
     * Start the count again from the two sensors: at START, and after running backward. They can't see the middle
     * spots, so this can be too low. That's OK: when the line reaches B, B stays blocked and the count catches up.
     */
    public void countFromSensors() {
        stopAll();
        stoppedAtFour = false;
        movingUp = false;
        usedSec = 0;
        boolean a = sensors.hasPollen(), b = sensors.isBBlocked();
        counted = a && b ? PollenSensors.CAPACITY : a ? 1 : 0;
        full = counted >= PollenSensors.CAPACITY;
        wasBlocked = b;
    }

    /** Call EVERY loop, before update(). wanted = the driver is holding the intake trigger. */
    public void setWanted(boolean wanted) {
        if (!wanted && intaking && !stoppedAtFour) {   // (if the 4th just came in, finish checking it first)
            intaking = false;
            usedSec = wasBlocked ? usedSec + sinceCounted.seconds() : 0;
        } else if (wanted && !intaking && !full && !pushingOut) {
            intaking = true;
            // A pollen still at B is already counted: give it time to roll forward, minus the time it already had.
            passSec = ROLL_UP_SEC - usedSec;
            sinceCounted.reset();
            sinceMovingUp.reset();
        }
    }

    /** A pollen was shot, so there's room for one more. */
    public void pollenShot() {
        if (full || stoppedAtFour) {
            movingUp = true;
            sinceMovingUp.reset();
        }
        counted = Math.max(0, counted - 1);
        full = false;
        stoppedAtFour = false;
    }

    /**
     * After a shot from 4 pollen: move the line up until the next pollen reaches A, and don't count during that.
     * (Pushing out a 5th slid the whole line back, so pollen that are already counted roll past B again.)
     */
    private void moveUp() {
        if (sensors.hasPollen()) {
            movingUp = false;     // the line is packed again: carry on counting at B
            wasBlocked = sensors.isBBlocked();
            passSec = POLLEN_PASS_SEC;
            sinceCounted.reset();
        } else if (sinceMovingUp.seconds() >= MOVE_UP_LIMIT_SEC) {
            movingUp = false;     // nothing reached A: stop, so a broken sensor can't let more in
            setFull();
        }
    }

    /** Call EVERY loop. feeding = the transfer is feeding the flywheel right now. */
    public void checkMissedShot(boolean feeding) {
        if (!feeding || sensors.hasPollen()) feedingNothing.reset();
        if (feedingNothing.seconds() < MISSED_SHOT_SEC) return;
        feedingNothing.reset();
        if (full) pollenShot();                                      // A is empty, so there can't be 4
        else if (intaking && !sensors.isBBlocked()) counted = 0;     // the intake pushes, but nothing comes: empty
    }

    // ---------------- For both ----------------

    /** The intake may pull pollen in right now. */
    public boolean mayIntake() { return intaking && !stoppedAtFour; }

    /** Run the intake backward right now, in case a 5th pollen got in. */
    public boolean isPushingOut() { return pushingOut; }

    /** True once 4 pollen are in, until the next start() or shot. Always false if the sensors aren't working. */
    public boolean isFull() { return sensors.working() && full; }
}
