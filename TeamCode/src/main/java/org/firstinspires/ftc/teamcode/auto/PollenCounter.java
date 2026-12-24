package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Counts pollen coming in, and says when to stop the intake: never more than 4 in the robot (rule G407).
 * It doesn't touch any motor. Whoever uses it runs the intake the way mayIntake() and isPushingOut() say.
 *
 *   counter.start(0);     // the intake is about to run
 *   counter.update();     // EVERY loop, after sensors.update()
 *   counter.stop();       // the intake is off again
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

    private final PollenSensors sensors;

    private boolean intaking = false;
    private int counted = 0;                 // pollen in the robot, counted at sensor B
    private boolean wasBlocked = false;      // sensor B, last loop
    private boolean stoppedAtFour = false;   // the 4th is at B: intake stopped, making sure it stays there
    private boolean full = false;
    private boolean pushingOut = false;      // intake running backward, in case a 5th got in
    private final ElapsedTime sinceCounted = new ElapsedTime(), sinceStopped = new ElapsedTime(),
            sincePushOut = new ElapsedTime();

    public PollenCounter(PollenSensors sensors) { this.sensors = sensors; }

    /** The intake is about to run. stillInside = how many pollen you know are in the robot (0 if you don't know). */
    public void start(int stillInside) {
        if (intaking) return;
        intaking = true;
        stoppedAtFour = false;
        counted = Math.max(sensors.hasPollen() ? 1 : 0, stillInside);
        wasBlocked = sensors.isBBlocked();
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
        if (sensors.working() && intaking) countPollen();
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

    /** The intake may pull pollen in right now. */
    public boolean mayIntake() { return intaking && !stoppedAtFour; }

    /** Run the intake backward right now, in case a 5th pollen got in. */
    public boolean isPushingOut() { return pushingOut; }

    /** True once 4 pollen are in, until the next start(). Always false if the sensors aren't working. */
    public boolean isFull() { return sensors.working() && full; }
}
