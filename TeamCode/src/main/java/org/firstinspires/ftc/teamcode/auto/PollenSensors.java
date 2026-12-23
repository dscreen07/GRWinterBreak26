package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Two beam breaks that show how much pollen is in the robot:
 *   A = the first spot, waiting for the transfer.  Blocked = there is pollen to shoot.
 *   B = the fourth spot, nearest the intake.       Blocked (and staying blocked) = full, 4 pollen.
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
     * B must stay blocked this long to count as "full". Every pollen passes B on its way in, so this must be
     * LONGER than one pollen takes to roll past. >>> Measure on v2.
     */
    public static double FULL_CONFIRM_SEC = 0.25;

    /** How many pollen fill the robot. */
    public static final int CAPACITY = 4;

    private DigitalChannel a, b;   // stay null until the sensors are installed
    private final Debounce spotA = new Debounce(), spotB = new Debounce();
    private boolean trusted = true;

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

    /** False = not installed or not trusted: use timing, and ignore hasPollen() and isFull(). */
    public boolean working() { return a != null && trusted; }

    /** A is blocked: there is pollen waiting for the transfer. */
    public boolean hasPollen() { return spotA.blocked; }

    /** B has stayed blocked long enough: the robot is full. */
    public boolean isFull() { return spotB.blocked && spotB.sinceChange.seconds() >= FULL_CONFIRM_SEC; }

    /** For the Driver Hub. */
    public String status() {
        if (a == null) return "not installed, using timing";
        String seen = "A " + (spotA.blocked ? "blocked" : "clear") + ", B " + (spotB.blocked ? "blocked" : "clear");
        return trusted ? seen : "NOT TRUSTED (read clear with preloads in), using timing. " + seen;
    }

    /** Ignores changes shorter than DEBOUNCE_SEC. */
    private static class Debounce {
        boolean blocked = false;
        final ElapsedTime sinceChange = new ElapsedTime();       // since "blocked" last changed
        private final ElapsedTime different = new ElapsedTime(); // how long the reading has disagreed with it
        private boolean first = true;

        void update(boolean reading) {
            if (first || reading == blocked) different.reset();
            if (first || different.seconds() >= DEBOUNCE_SEC) {
                if (reading != blocked) sinceChange.reset();
                blocked = reading;
                first = false;
            }
        }
    }
}
