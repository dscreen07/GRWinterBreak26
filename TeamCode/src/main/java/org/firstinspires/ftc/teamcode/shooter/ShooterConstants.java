package org.firstinspires.ftc.teamcode.shooter;

/**
 * EDIT THIS FILE for your robot. Every number here is a placeholder until you
 * run ShooterCharacterization and ShooterTuner.
 */
public final class ShooterConstants {
    private ShooterConstants() {}

    // ---- Hardware names (must match your Robot Configuration) ----
    public static final String LEADER_MOTOR = "shooter";       // the shooter motor (must have encoder cable plugged in)
    public static final String FOLLOWER_MOTOR = null;           // single-motor shooter. Only set a name if you add a 2nd motor.
    public static final boolean LEADER_REVERSED = false;        // flip if the wheel spins backwards
    public static final boolean FOLLOWER_REVERSED = true;       // ignored when FOLLOWER_MOTOR is null

    // ---- Motor: goBILDA 5000-0002-4008 (from spec sheet) ----
    // 12 V nominal, 5800 RPM tested no-load, 0.25 A no-load, 9.2 A stall,
    // encoder 28 pulses/rev ON THE MOTOR SHAFT.
    public static final double MOTOR_TICKS_PER_REV = 28.0;
    public static final double MOTOR_FREE_RPM_TESTED = 5800.0;
    public static final double MOTOR_STALL_AMPS = 9.2;
    public static final double MOTOR_FREE_AMPS = 0.25;

    // Motor revolutions per ONE flywheel revolution.
    // Direct drive = 1.0. Belt 1:2 speed-UP (wheel spins 2x motor) = 0.5.
    // Only affects the RPM shown on telemetry - all control is in motor encoder ticks.
    public static final double MOTOR_REVS_PER_WHEEL_REV = 1.0;

    public static final double TICKS_PER_WHEEL_REV = MOTOR_TICKS_PER_REV * MOTOR_REVS_PER_WHEEL_REV;

    /** kV predicted from the spec sheet (volts per motor tick/s). Real kV should land near this. */
    public static double specKv() {
        double r = 12.0 / MOTOR_STALL_AMPS;                      // winding resistance, ohms
        double freeTps = MOTOR_FREE_RPM_TESTED * MOTOR_TICKS_PER_REV / 60.0;
        return (12.0 - r * MOTOR_FREE_AMPS) / freeTps;            // ~0.00431
    }

    // ---- Feedforward (from ShooterCharacterization) ----
    public static double kS = 0.7122;     // volts
    public static double kV = 0.004433;     // volts per tick/s. Spec sheet predicts ~0.0043; expect 0.0042-0.0050 with a flywheel attached.

    // ---- Feedback (from ShooterTuner) ----
    public static double kP = 0.02489;     // volts per tick/s of error. Start ~0.005, raise until it oscillates, then back off ~30%.
    public static double kI = 0.0;     // leave 0 unless you see a steady offset after warm-up

    // Full power when the wheel drops more than this below target (ticks/s). 0 = off.
    public static double RECOVERY_BOOST_TPS = 76.0;

    // ---- Ready gate ----
    public static double READY_TOLERANCE_TPS = 40.0;
    public static double READY_HOLD_SEC = 0.08;

    // ---- Shot targets (ticks/s) - fill in from testing ----
    public static double TARGET_NEAR = 1680;
    public static double TARGET_FAR = 1680;

    /**
     * The lowest battery voltage you expect to see under load late in a match.
     * Targets must be reachable at this voltage or the shooter WILL be weaker at
     * the end of the match no matter how good the code is.
     */
    public static final double DESIGN_MIN_VOLTS = 11.5;

    // Recommended: keep steady-state volts at or below this fraction of DESIGN_MIN_VOLTS
    // so there is spare voltage to recover after each shot.
    public static final double HEADROOM_FRACTION = 0.85;

    public static double rpmToTps(double rpm) { return rpm * TICKS_PER_WHEEL_REV / 60.0; }
    public static double tpsToRpm(double tps) { return tps * 60.0 / TICKS_PER_WHEEL_REV; }
}
