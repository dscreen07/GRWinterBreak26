package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Two beam breaks that show how much pollen is in the robot:
 *   A = the first spot, waiting for the transfer.  Blocked = there is pollen to shoot.
 *   B = the fourth spot, nearest the intake.       AutoScoring counts the pollen going past it.
 *
 * This class only READS sensors, so it's safe to use during INIT.
 */
public class PollenSensors {
    /** >>> Set to true once both sensors are mounted and tested. While it's false, Auto uses timing instead. */
    public static boolean SENSORS_INSTALLED = false;

    // >>> Names must match the Robot Configuration on the Driver Hub exactly.
    public static String A_NAME = "pollenA";
    public static String B_NAME = "pollenB";

    /** true = the sensor reads LOW when its beam is blocked. >>> Test each one: block the beam by hand. */
    public static boolean A_ACTIVE_LOW = true;
    public static boolean B_ACTIVE_LOW = true;

    /** A sensor must read the same this long before the code believes it, so a flicker is ignored. */
    public static double DEBOUNCE_SEC = 0.05;
    /**
     * After the 4th pollen reaches B, the intake is stopped and B must stay blocked this long to count as "full".
     * If B clears sooner, that pollen was only passing through, and the intake starts again.
     */
    public static double FULL_CONFIRM_SEC = 0.25;

    /** TeleOp: B blocked while A is clear for this long, with the intake on = something's wrong. See looksWrong(). */
    public static double SENSOR_ODD_SEC = 1.0;

    /** The most pollen the robot may hold (rule G407). */
    public static final int CAPACITY = 4;

    private DigitalChannel a, b;   // stay null until the sensors are installed
    private final Debounce spotA = new Debounce(), spotB = new Debounce();
    private boolean trusted = true;
    private boolean odd = false, wasAsked = false;
    private final ElapsedTime oddTimer = new ElapsedTime();

    public PollenSensors(HardwareMap hardwareMap) {
        if (!SENSORS_INSTALLED) return;
        a = hardwareMap.get(DigitalChannel.class, A_NAME);
        b = hardwareMap.get(DigitalChannel.class, B_NAME);
        a.setMode(DigitalChannel.Mode.INPUT);
        b.setMode(DigitalChannel.Mode.INPUT);
    }

    /** Call every loop, after the bulk cache is cleared (shooter.update() does that). */
    public void update() {
        if (a == null) return;
        spotA.update(a.getState() != A_ACTIVE_LOW);
        spotB.update(b.getState() != B_ACTIVE_LOW);
    }

    /**
     * Call once at START. The preloads are already in, so the sensors should see them. If one reads clear, it may
     * have a loose wire: don't trust the sensors in this match, and use timing instead.
     */
    public void checkPreloads(int preloaded) {
        if (preloaded >= 1 && !spotA.blocked) trusted = false;
        if (preloaded >= CAPACITY && !spotB.blocked) trusted = false;
    }

    /** False = not installed or not trusted: use timing, and ignore hasPollen() and isBBlocked(). */
    public boolean working() { return a != null && trusted; }

    /** A is blocked: there is pollen waiting for the transfer. */
    public boolean hasPollen() { return spotA.blocked; }

    /** B is blocked: a pollen is at the fourth spot, or just passing it on the way in. */
    public boolean isBBlocked() { return spotB.blocked; }

    /**
     * Call every loop. Pollen wait in a line, so the first spot (A) fills up before the last one (B). So A clear while
     * B is blocked, or while 4 are counted, can only be normal for a moment (a pollen rolling in, or a gap after a
     * shot). If the intake is pushing and it stays that way, a sensor is probably loose or dirty, or a pollen is stuck.
     */
    public boolean looksWrong(boolean intakeWanted, boolean fourCounted) {
        boolean impossible = working() && !spotA.blocked && (spotB.blocked || fourCounted);
        if (!impossible) odd = false;
        // With the intake off, nothing pushes the line forward, so a gap at A is normal: don't time it.
        if (!impossible || (!intakeWanted && !odd)) oddTimer.reset();
        else if (oddTimer.seconds() >= SENSOR_ODD_SEC) odd = true;
        if (!wasAsked) oddTimer.reset();   // first loop: time spent in INIT doesn't count
        wasAsked = true;
        return odd;
    }

    /** For the Driver Hub. */
    public String status() {
        if (a == null) return "not installed, using timing";
        String seen = "A " + (spotA.blocked ? "blocked" : "clear") + ", B " + (spotB.blocked ? "blocked" : "clear");
        return trusted ? seen : "NOT TRUSTED (read clear with preloads in), using timing. " + seen;
    }

    /** Ignores changes shorter than DEBOUNCE_SEC. */
    private static class Debounce {
        boolean blocked = false;
        private final ElapsedTime different = new ElapsedTime(); // how long the reading has disagreed with it
        private boolean first = true;

        void update(boolean reading) {
            if (first || reading == blocked) different.reset();
            if (first || different.seconds() >= DEBOUNCE_SEC) {
                blocked = reading;
                first = false;
            }
        }
    }
}
