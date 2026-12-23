package org.firstinspires.ftc.teamcode.shooter;

/**
 * EDIT THIS FILE for your intake + transfer. Names must match your Robot
 * Configuration on the Driver Hub exactly (capitals count).
 */
public final class IntakeTransferConstants {
    private IntakeTransferConstants() {}

    // ---- Intake ----
    public static final String INTAKE_MOTOR = "intake";
    public static final boolean INTAKE_REVERSED = true;   // flip if it spits scoring elements out instead of pulling them in
    public static double INTAKE_POWER = 1.0;
    public static double INTAKE_REVERSE_POWER = 0.6;

    /**
     * Jam detection: if intake current stays above this many amps for
     * JAM_TIME_SEC, reverse for JAM_REVERSE_SEC, then resume.
     * 0 = OFF. Turn it on AFTER watching "Intake current" on telemetry:
     * set it ~1.5 A above the highest current you see during normal intaking.
     */
    public static double JAM_CURRENT_AMPS = 0.0;
    public static double JAM_TIME_SEC = 0.25;
    public static double JAM_REVERSE_SEC = 0.3;
    /** Current is a slow (non-bulk) hub read, so only read it this often. */
    public static double CURRENT_READ_PERIOD_SEC = 0.1;

    // ---- Transfer (moves scoring elements from the intake into the flywheel) ----
    public static final String TRANSFER_MOTOR = "transfer";
    public static final boolean TRANSFER_REVERSED = false; // flip if it pushes scoring elements away from the flywheel
    /** Power while feeding a shot. Lower = more consistent spacing between shots. */
    public static double TRANSFER_FEED_POWER = 0.8;
    public static double TRANSFER_REVERSE_POWER = 0.5;
    /** Power for the manual transfer-forward button (right bumper). */
    public static double TRANSFER_MANUAL_POWER = 0.5;

    /**
     * Slow transfer power while intaking, to pull scoring elements up toward the shooter.
     * 0 = OFF (default). ONLY turn on if your transfer can stage scoring elements WITHOUT
     * touching the flywheel - otherwise scoring elements get launched (or scuffed) at
     * random times.
     */
    public static double TRANSFER_INDEX_POWER = 0.0;
}
