package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * BSRKR Infinite Turret: goBILDA 1150 rpm Yellow Jacket motor, belt and pulleys, with your own
 * P + feedforward loop, zeroed by a homing switch.
 *
 * The turret can turn forever (no cable limits), so it always takes the SHORTEST WAY to the target:
 * from +170 to -170 degrees is a 20 degree move, not 340.
 *
 * The numbers below are from the v1 robot. They are starting points: measure them again.
 *
 * Zeroing:
 *  - The homing switch is built into the turret base. It triggers over a small zone once per turn.
 *  - HOMING: after START, the turret turns slowly ONE way (HOMING_DIR) until it has passed all the way
 *    over the switch. Zero = the CENTER of the zone. If it hasn't found it after HOMING_TIME_LIMIT_SEC,
 *    the motor turns off. The turret does not aim until homing is done.
 *    Place the turret just before the switch, so homing is quick.
 *  - RE-ZEROING: every slow pass over the switch in the homing direction measures zero again, so a
 *    skipped belt tooth is corrected. Passes the other way are ignored: a switch turns on and off at
 *    slightly different spots in each direction, which would move zero back and forth.
 *  - AUTO -> TELEOP: the zero is remembered (static) from one OpMode to the next, and the encoder
 *    is NOT reset, so TeleOp aims right away instead of homing from wherever Auto left the turret.
 *    Auto and the test OpModes call forgetHome() first, so they always home fresh.
 *    If the robot app restarts (or the hub loses power), the turret homes again after START.
 */
public class MotorTurretActuator implements TurretActuator {
    // ---- hardware: TODO confirm on the comp bot ----
    /** Encoder ticks per motor OUTPUT rev. 1150 rpm Yellow Jacket (5203-2402-0005, 5.2:1): 145.1 per spec sheet. */
    public static double MOTOR_TICKS_PER_REV = 145.1;
    /**
     * MOTOR revs per ONE TURRET rev = turret pulley teeth / motor pulley teeth.
     * >>> PLACEHOLDER: this is the v1 value (38T -> 119T). The new pulley sizes aren't decided yet.
     */
    public static double GEAR_RATIO = 119.0 / 38.0;
    /**
     * >>> Set to true AFTER you enter the real GEAR_RATIO. While it's false the turret motor stays off,
     *     because a wrong ratio makes every angle wrong.
     */
    public static boolean GEAR_RATIO_CONFIRMED = false;
    public static boolean REVERSED = true;   // comp bot: counterclockwise (seen from above) must read POSITIVE (set in step 6)

    // ---- homing switch ----
    /** true if the switch reads LOW (getState() == false) when the turret is at the switch. >>> Test on the robot. */
    public static boolean HOME_ACTIVE_LOW = true;
    /** Turret angle (radians, relative to robot forward, CCW +) at the CENTER of the switch zone. >>> Measure on the robot. */
    public static double HOME_ANGLE = Math.toRadians(62.95);   // trimmed live 2026-12-03 so turret 0 = launcher straight ahead (was 74.45)
    /** Ignore a pass if the trigger zone looks wider than this (bad reading / stopped mid-zone and wiggled). */
    public static double MAX_ZONE_DEG = 30.0;
    /** A re-zero bigger than this means the turret LOST its position (belt skipping many teeth, jam,
     *  encoder dropout). The turret then STOPS and asks for a re-home instead of trusting either zero. */
    public static double MAX_REZERO_CORRECTION_DEG = 12.0;
    /** Only re-zero on passes slower than this, so a fast swing can't smear the edges. */
    public static double MAX_REZERO_SPEED_DEG_S = 120.0;

    // ---- homing ----
    /** Which way the turret turns to find the switch: +1 = left (counterclockwise), -1 = right. */
    public static int HOMING_DIR = 1;
    /**
     * Homing gives up after this many seconds and turns the motor off.
     * >>> PLACEHOLDER: time one full turn at HOMING_POWER on the robot, then add a margin.
     */
    public static double HOMING_TIME_LIMIT_SEC = 6.0;
    /**
     * Raising this changes where the switch triggers (a faster turret moves further before the code sees
     * the switch), so trim HOME_ANGLE again after ANY change.
     */
    public static double HOMING_POWER = 0.10;   // comp bot: 0.08 stalled, 0.10 sweeps (2026-12-03)

    // ---- control: TODO tune on the comp bot ----
    public static double kP = 0.0025;    // tuned on comp bot 2026-12-03 (overshoots at 0.004)
    public static double kD = 0.0;       // add only if it overshoots
    public static double kV = 0.0004;    // ~1 / (turret free speed in ticks/s). Raise slowly if it lags, lower if it runs ahead
    public static double kS = 0.10;      // static friction kick: tuned on comp bot 2026-12-03 (reaches target, no stutter)
    public static double MAX_POWER = 0.4;      // fast, low-reduction turret: raise only after tuning
    /** Below this chassis-turn speed (ticks/s of turret, ~5 deg/s), don't add the friction kick for tracking. */
    public static double TRACK_MIN_TICKS_S = 6;
    /**
     * When the target is almost straight behind the launcher, left and right are equally short, so tiny
     * changes could make the turret switch direction over and over. If the target is more than this many
     * degrees away, keep turning the way the turret is already turning.
     */
    public static double FLIP_KEEP_DEG = 170.0;
    public static double DEADBAND_TICKS = 2;   // ~1.6 deg of turret: stops the 1-tick hunting/whine at the target

    private final DcMotorEx motor;
    private final DigitalChannel home;   // null = no switch: turret must start at HOME_ANGLE
    private final double ticksPerRad;

    private double zeroTicks = 0;        // encoder count at the center of the switch zone
    private boolean homed;
    private boolean inZone = false;
    private int entryTicks = 0;
    private boolean goodEntry = false;   // the pass started the right way: homing direction, not too fast
    private boolean firstLook = true;
    private int lastPos = 0;
    private int moveDir = 0;             // which way the turret really moved last: +1 left, -1 right
    private long homingStartNs = 0;      // 0 = homing hasn't started

    // Remembered between OpModes (same robot app session).
    private static boolean sessionHomed = false;
    private static double sessionZeroTicks = 0;

    /** Call BEFORE creating the turret when the turret was placed by hand (start of Auto, test OpModes). */
    public static void forgetHome() { sessionHomed = false; }

    private double lastErr = Double.NaN;
    private double turnDir = 0;          // which way the turret was last told to turn: +1 left, -1 right
    private long lastNs = 0;

    // telemetry
    public boolean homingFailed = false;
    public double lastCorrectionDeg = Double.NaN;   // how far zero moved at the last re-zero (belt skip shows here)
    public int zeroCount = 0;
    public int falseTriggers = 0;                   // big position mismatches seen at the switch
    public double lastFalseTriggerDeg = Double.NaN; // size of the last mismatch (deg)
    public boolean zeroSuspect = false;             // true = turret stopped, restart the OpMode to re-home

    public MotorTurretActuator(HardwareMap hw, String motorName, String homeSwitchName) {
        motor = hw.get(DcMotorEx.class, motorName);
        if (REVERSED) motor.setDirection(DcMotor.Direction.REVERSE);
        boolean keepZero = sessionHomed && homeSwitchName != null;
        // Resetting the encoder doesn't move anything. Skip it when the zero from Auto is kept.
        if (!keepZero) motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        ticksPerRad = MOTOR_TICKS_PER_REV * GEAR_RATIO / (2 * Math.PI);

        if (homeSwitchName != null) {
            home = hw.get(DigitalChannel.class, homeSwitchName);
            home.setMode(DigitalChannel.Mode.INPUT);
            homed = keepZero;
            if (keepZero) zeroTicks = sessionZeroTicks;
        } else {
            home = null;
            homed = true;   // no switch: assume the turret was placed exactly at HOME_ANGLE
        }
    }

    /** True when the turret knows its angle. Never true until the gear ratio is confirmed. */
    public boolean isHomed() { return GEAR_RATIO_CONFIRMED && homed; }

    /** Short message for the Driver Hub: what the turret is doing, or what's wrong. */
    public String status() {
        if (!GEAR_RATIO_CONFIRMED) return "OFF: SET GEAR_RATIO";
        if (zeroSuspect) return "POSITION LOST: restart the OpMode";
        if (homingFailed) return "HOMING FAILED";
        return homed ? "homed" : "homing...";
    }

    /** For the INIT screen: where to place the turret by hand. */
    public static String placementTip() {
        return "Place the turret just before the switch. It homes by turning " + (HOMING_DIR > 0 ? "LEFT" : "RIGHT") + ".";
    }

    private boolean atSwitch() {
        boolean s = home.getState();
        return HOME_ACTIVE_LOW ? !s : s;
    }

    @Override public double angle() { return (motor.getCurrentPosition() - zeroTicks) / ticksPerRad + HOME_ANGLE; }

    /**
     * Watch the switch every loop: find the center of each good pass and zero on it.
     * A good pass goes all the way over the switch in the homing direction, and not too fast.
     */
    private void watchSwitch() {
        if (home == null) return;
        int pos = motor.getCurrentPosition();
        boolean present = atSwitch();
        if (firstLook) {
            // Starting ON the switch: this pass began in the middle of the zone, so its center would
            // be wrong. goodEntry stays false, and the pass is ignored.
            firstLook = false;
            inZone = present;
            lastPos = pos;
        }
        if (pos != lastPos) moveDir = pos > lastPos ? 1 : -1;
        lastPos = pos;

        // Homing itself may be faster than the re-zero limit: it always runs at the same slow power.
        double speedDegS = Math.toDegrees(Math.abs(motor.getVelocity()) / ticksPerRad);
        boolean goodPass = moveDir == HOMING_DIR && (speedDegS < MAX_REZERO_SPEED_DEG_S || !homed);

        if (present && !inZone) {
            inZone = true;
            entryTicks = pos;
            goodEntry = goodPass;
        } else if (!present && inZone) {
            inZone = false;
            double zoneDeg = Math.toDegrees((pos - entryTicks) * HOMING_DIR / ticksPerRad);
            if (goodEntry && goodPass && zoneDeg > 0.2 && zoneDeg < MAX_ZONE_DEG) {
                setZero((entryTicks + pos) / 2.0);
            }
        }
    }

    /** A good pass ended: use the center of the zone as the new zero, unless it's too far off. */
    private void setZero(double mid) {
        if (homed) {
            // Wrapped, because after a full turn the switch is at the same angle again:
            // 360 degrees of ticks is a correction of 0, not a mistake.
            double corrDeg = Math.toDegrees(Turret.wrap((mid - zeroTicks) / ticksPerRad));
            if (Math.abs(corrDeg) > MAX_REZERO_CORRECTION_DEG) {
                falseTriggers++;
                lastFalseTriggerDeg = corrDeg;
                zeroSuspect = true;   // position lost: stop the turret until re-homed
                sessionHomed = false;
                return;
            }
            lastCorrectionDeg = corrDeg;
        }
        zeroTicks = mid;
        homed = true;
        zeroCount++;
        sessionHomed = true;
        sessionZeroTicks = mid;
    }

    /** One loop of homing: turn one way until watchSwitch() finds the switch, or time runs out. */
    private void homingStep() {
        long now = System.nanoTime();
        if (homingStartNs == 0) homingStartNs = now;   // first loop after START
        if ((now - homingStartNs) / 1e9 > HOMING_TIME_LIMIT_SEC) {
            homingFailed = true;
            motor.setPower(0);
            return;
        }
        turnDir = HOMING_DIR;
        motor.setPower(HOMING_DIR * HOMING_POWER);
    }

    /** Shortest way to the target (radians, + = left), without switching direction near 180 degrees. */
    private double shortestError(double angleRad) {
        double err = Turret.wrap(angleRad - angle());
        if (Math.abs(err) > Math.toRadians(FLIP_KEEP_DEG) && err * turnDir < 0) {
            err += turnDir * 2 * Math.PI;   // same target, reached the way the turret is already turning
        }
        turnDir = Math.signum(err);
        return err;
    }

    @Override public void setAngle(double angleRad, double headingRate) {
        if (!GEAR_RATIO_CONFIRMED) { motor.setPower(0); return; }
        watchSwitch();
        if (zeroSuspect) { motor.setPower(0); return; }   // never drive on a position we know is wrong
        if (!homed) {
            if (!homingFailed) homingStep(); else motor.setPower(0);
            return;                           // never aim from an unknown zero
        }

        double err = shortestError(angleRad) * ticksPerRad;
        long now = System.nanoTime();
        double dErr = 0;
        // A jump of more than half a turn means the direction changed, not that the turret moved: skip kD once.
        boolean jumped = Math.abs(err - lastErr) > Math.PI * ticksPerRad;
        if (!Double.isNaN(lastErr) && !jumped && now > lastNs) dErr = (err - lastErr) / ((now - lastNs) / 1e9);
        lastErr = err; lastNs = now;

        // Counter-rotate against chassis turn. When tracking a turn, push through friction in the
        // direction of motion (kS) so the turret glides instead of stick-slipping tick to tick.
        double velTicks = -headingRate * ticksPerRad;
        boolean tracking = Math.abs(velTicks) > TRACK_MIN_TICKS_S;
        double ff = kV * velTicks + (tracking ? Math.signum(velTicks) * kS : 0);
        double power = (Math.abs(err) < DEADBAND_TICKS) ? ff
                : kP * err + kD * dErr + (tracking ? ff : Math.signum(err) * kS + kV * velTicks);
        motor.setPower(Math.max(-MAX_POWER, Math.min(MAX_POWER, power)));
    }
}
