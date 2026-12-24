package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Counts pollen coming in, and says when to stop the intake: never more than 4 in the robot (rule G407).
 * It doesn't touch any motor. Whoever uses it runs the intake the way mayIntake() and isPushingOut() say.
 *
 * AUTO:   start(), update() EVERY loop after sensors.update(), stop()
 * TELEOP: the driver presses and lets go all the time, so there the count has to carry on:
 *         countFromSensors() once at START, then setShooting(trigger), setWanted(trigger) and update() EVERY loop,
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
    public static double ROLL_UP_SEC = 0.15;
    /**
     * TeleOp: while moving the line up, run the intake backward this long once B sees a pollen. It knocks away the
     * pollen waiting at the mouth, so moving up doesn't pull in one too many. It should move the line back a little
     * more than one pollen: both a shorter and a longer time let a 5th in more often.
     * >>> Placeholder: measure on v2 before you trust the pollen limit (steps in PROJECT_NOTES.md).
     */
    public static double NUDGE_BACK_SEC = 0.25;
    /** TeleOp: after a shot, the longest the intake runs to bring the next one to A. */
    public static double MOVE_UP_LIMIT_SEC = 0.75;
    /**
     * TeleOp: the pollen at A has been gone this long while feeding, but the wheel didn't notice a shot: count it.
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
    private boolean movingUp = false;           // TeleOp: after a shot, see moveUp()
    private boolean shooting = false;           // TeleOp: the driver is holding a shoot button
    private boolean unloading = false;          // TeleOp: shooting, so no collecting, see setShooting()
    private boolean nudged = false;             // TeleOp: already ran backward during this move up
    private boolean triedAgain = false;         // TeleOp: moved up once more, because A was empty with 4 loaded
    private boolean seenAtA = false;            // TeleOp: A saw a pollen since the last shot
    private double pushSec = PUSH_OUT_SEC;      // how long to run backward this time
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
        if (sincePushOut.seconds() >= pushSec) pushingOut = false;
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
        pushBack(PUSH_OUT_SEC);
    }

    private void pushBack(double seconds) {
        pushingOut = true;
        pushSec = seconds;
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
        unloading = false;
        usedSec = 0;
        boolean a = sensors.hasPollen(), b = sensors.isBBlocked();
        counted = a && b ? PollenSensors.CAPACITY : a ? 1 : 0;
        full = counted >= PollenSensors.CAPACITY;
        wasBlocked = b;
    }

    /**
     * Call EVERY loop, before pollenShot(). shooting = the driver is holding a shoot button.
     * After a shot with it held, you're UNLOADING: the intake doesn't collect. It only moves the next pollen up after
     * each shot (or takes in a new one, if the robot is empty). Let go of the button to collect again.
     */
    public void setShooting(boolean shooting) {
        this.shooting = shooting;
        if (!shooting && unloading) {
            unloading = false;
            if (sensors.hasPollen() && sensors.isBBlocked()) setFull();   // one came in while moving up: 4 again
        }
    }

    /** Call EVERY loop, before update(). wanted = the driver is holding the intake trigger. */
    public void setWanted(boolean wanted) {
        if (!wanted && intaking && !stoppedAtFour) {   // (if the 4th just came in, finish checking it first)
            intaking = false;
            usedSec = wasBlocked ? usedSec + sinceCounted.seconds() : 0;
        } else if (wanted && !intaking && !full && !pushingOut && (!unloading || movingUp)) {
            intaking = true;
            // A pollen still at B is already counted: give it time to roll forward, minus the time it already had.
            passSec = ROLL_UP_SEC - usedSec;
            sinceCounted.reset();
            sinceMovingUp.reset();
        }
    }

    /** A shot is confirmed: count down by one. (The count is also set to 0 when moveUp() finds the robot empty.) */
    public void pollenShot() {
        if (full || stoppedAtFour || shooting) startMovingUp();
        counted = Math.max(0, counted - 1);
        seenAtA = false;
        triedAgain = false;
    }

    /** setWanted() starts the intake for this, as soon as the driver holds the intake trigger. */
    private void startMovingUp() {
        unloading = shooting;
        movingUp = true;
        nudged = false;
        intaking = false;
        full = false;
        stoppedAtFour = false;
    }

    /**
     * After a shot: move the line up until the next pollen reaches A, and don't count during that.
     * (Running backward slid the whole line back, so pollen that are already counted roll past B again.)
     */
    private void moveUp() {
        boolean atB = sensors.isBBlocked();
        if (sensors.hasPollen()) {
            movingUp = false;     // the next one is ready
            wasBlocked = atB;
            passSec = POLLEN_PASS_SEC;
            sinceCounted.reset();
            if (unloading) intaking = false;   // wait for the next shot
        } else if (unloading && atB && !nudged) {
            nudged = true;        // more pollen is coming in: back off once, to leave a gap behind this one
            intaking = false;     // setWanted() starts it again
            pushBack(NUDGE_BACK_SEC);
        } else if (sinceMovingUp.seconds() >= MOVE_UP_LIMIT_SEC) {
            if (atB) {
                movingUp = false;     // B sees pollen but A doesn't: stop, so a broken sensor can't let more in
                setFull();
            } else {
                counted = 0;          // nothing at A or B: empty. Keep running until the next one comes
                wasBlocked = false;
                if (!unloading) movingUp = false;
            }
        }
    }

    /** Call EVERY loop. feeding = the transfer is feeding the flywheel right now. */
    public void checkMissedShot(boolean feeding) {
        if (sensors.hasPollen()) {
            seenAtA = true;
            triedAgain = false;
        }
        if (!feeding || sensors.hasPollen()) feedingNothing.reset();
        // A had a pollen, the transfer took it, and it's still gone: that confirms a shot too. Only once per pollen.
        if (seenAtA && feedingNothing.seconds() >= MISSED_SHOT_SEC) pollenShot();
        // 4 loaded, but none of them reached A yet, so there's nothing to feed: move them up. No shot, so no counting
        // down. Only once: if A still sees nothing, it's probably broken.
        if (full && !seenAtA && !triedAgain && feedingNothing.seconds() >= MISSED_SHOT_SEC) {
            triedAgain = true;
            startMovingUp();
        }
    }

    // ---------------- For both ----------------

    /** The intake may pull pollen in right now. */
    public boolean mayIntake() { return intaking && !stoppedAtFour; }

    /** Run the intake backward right now, in case a 5th pollen got in. */
    public boolean isPushingOut() { return pushingOut; }

    /** True once 4 pollen are in, until the next start() or shot. Always false if the sensors aren't working. */
    public boolean isFull() { return sensors.working() && full; }
}
