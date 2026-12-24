package org.firstinspires.ftc.teamcode.lights;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Two goBILDA RGB Indicator Lights (3118-0808-0002). They plug into servo ports, and the servo position picks the color.
 *
 *   ledHive    violet = your FAR cell is up, orange = your AUDIENCE cell is up
 *              blinking white = not sure: the camera hasn't seen it lately
 *   ledShoot   off = flywheel off, yellow = not ready yet, green = ready to shoot
 *              blinking = 4 pollen held: stop collecting (white if the flywheel is off)
 *   both       two white blinks together = the 4-pollen limit was turned off or on
 *
 *   lights.showHive(...);  lights.showShooter(...);  lights.update();   // EVERY loop, after START
 *
 * Nothing lights up when this is created (INIT). If a light isn't plugged in or named, it's skipped.
 * WIRING: use the Control or Expansion Hub's own servo ports. 6V from a servo power module may only power servos (R613).
 */
public class IndicatorLights {
    // ---- Driver Hub configuration names (type: Servo) ----
    public static final String HIVE_LIGHT = "ledHive";
    public static final String SHOOT_LIGHT = "ledShoot";

    // ---- Colors: servo positions from goBILDA's product page. Not red or blue: they look like alliance colors. ----
    // Also on their chart: sage 0.444, azure 0.555 (looks blue).
    public static double OFF = 0.0;
    public static double WHITE = 1.0;
    public static double FAR_COLOR = 0.715;        // violet (their number is 0.722, but just above that it turns white)
    public static double AUDIENCE_COLOR = 0.333;   // orange
    public static double NOT_READY_COLOR = 0.388;  // yellow
    public static double READY_COLOR = 0.500;      // green

    /** Blinks per second. The rules don't want lights that flash faster than 5 per second (R202), so stay below 5. */
    public static double BLINKS_PER_SEC = 2.0;
    /** The camera's reading of the hive is too old after this many seconds. */
    public static double HIVE_LED_STALE_SEC = 2.0;

    private final Servo hiveLight, shootLight;   // null = not plugged in
    private double hiveColor = OFF, shootColor = OFF;
    private boolean hiveBlinks = false, shootBlinks = false;
    private double hiveSent = -1, shootSent = -1;
    private final ElapsedTime clock = new ElapsedTime(), sinceSignal = new ElapsedTime();
    private boolean signaling = false;

    public IndicatorLights(HardwareMap hardwareMap) {
        hiveLight = hardwareMap.tryGet(Servo.class, HIVE_LIGHT);
        shootLight = hardwareMap.tryGet(Servo.class, SHOOT_LIGHT);
        // No setPosition() here: the lights stay as they are during INIT.
    }

    /** readingAgeSec = how long ago the camera (or the driver) last said which cell is up. */
    public void showHive(boolean farIsUp, double readingAgeSec) {
        hiveBlinks = readingAgeSec > HIVE_LED_STALE_SEC;
        hiveColor = hiveBlinks ? WHITE : farIsUp ? FAR_COLOR : AUDIENCE_COLOR;
    }

    /** ready = the shooter would fire right now: the wheel is READY and the turret is on target. */
    public void showShooter(boolean wheelOn, boolean ready, boolean fourHeld) {
        shootBlinks = fourHeld;
        if (wheelOn) shootColor = ready ? READY_COLOR : NOT_READY_COLOR;
        else shootColor = fourHeld ? WHITE : OFF;   // a light that's off can't blink
    }

    /** Both lights blink white twice. */
    public void blinkBothTwice() {
        signaling = true;
        sinceSignal.reset();
    }

    /** Call EVERY loop after START. */
    public void update() {
        if (signaling && sinceSignal.seconds() >= 2 / BLINKS_PER_SEC) signaling = false;
        if (signaling) {
            double color = lit(sinceSignal) ? WHITE : OFF;
            send(color, color);
        } else {
            boolean lit = lit(clock);
            send(hiveBlinks && !lit ? OFF : hiveColor, shootBlinks && !lit ? OFF : shootColor);
        }
    }

    public void off() { send(OFF, OFF); }

    /** For the Driver Hub: which lights are missing? Empty if both were found. */
    public String missing() {
        return (hiveLight == null ? HIVE_LIGHT + " not found. " : "") + (shootLight == null ? SHOOT_LIGHT + " not found" : "");
    }

    /** Each blink is dark first, then lit. */
    private static boolean lit(ElapsedTime timer) { return (timer.seconds() * BLINKS_PER_SEC) % 1.0 >= 0.5; }

    /** Only sends a color when it changes, because every message to the hub slows the loop down. */
    private void send(double hive, double shoot) {
        if (hiveLight != null && hive != hiveSent) hiveLight.setPosition(hive);
        if (shootLight != null && shoot != shootSent) shootLight.setPosition(shoot);
        hiveSent = hive;
        shootSent = shoot;
    }
}
