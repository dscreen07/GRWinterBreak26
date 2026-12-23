package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * TEST BOT: Axon servo turret.
 * Servo position 0..1 maps linearly onto SERVO_RANGE_DEG of servo rotation, divided by the
 * servo-to-turret gear ratio. No feedforward: the servo runs its own internal position loop.
 */
public class ServoTurretActuator implements TurretActuator {
    // TODO measure on the test bot [DONE 11-18-2026]
    /** Servo rotation across its full 0..1 command range (Axon range is programmable: check what yours is set to). */
    public static double SERVO_RANGE_DEG = 313.0;   // test bot, measured 11-18-2026 (0->1 sweep)
    /** SERVO revolutions per TURRET revolution (1.0 = direct drive). */
    public static double SERVO_TO_TURRET_RATIO = 1.0;
    /** Servo position (0..1) where the turret points straight forward. */
    public static double CENTER_POS = 0.39;   // test bot: launcher straight forward, measured 2026-11-18
    /** Flip if the turret turns clockwise when position increases. */
    public static boolean REVERSED = false;   // test bot: increasing position turns the turret (green gear) counterclockwise
    /** Axon analog feedback: volts at servo position 0 and 1 (measure). Only used if feedback is wired. */
    public static double V_AT_0 = 0.0, V_AT_1 = 3.3;

    private final Servo servo;
    private final AnalogInput feedback;   // may be null
    private final double radPerPos;
    private double commanded = 0;

    /** feedbackName = analog port name for the Axon's 4th (feedback) wire, or null if not wired. */
    public ServoTurretActuator(HardwareMap hw, String servoName, String feedbackName) {
        servo = hw.get(Servo.class, servoName);
        feedback = feedbackName == null ? null : hw.get(AnalogInput.class, feedbackName);
        radPerPos = Math.toRadians(SERVO_RANGE_DEG) / SERVO_TO_TURRET_RATIO * (REVERSED ? -1 : 1);
    }

    @Override public void setAngle(double angleRad, double headingRate) {
        commanded = angleRad;
        double pos = CENTER_POS + angleRad / radPerPos;
        servo.setPosition(Math.max(0, Math.min(1, pos)));
    }

    @Override public double angle() {
        if (feedback == null) return commanded;                 // no measurement: assume it got there
        double pos = (feedback.getVoltage() - V_AT_0) / (V_AT_1 - V_AT_0);
        return (pos - CENTER_POS) * radPerPos;
    }

    // Limits = whatever the servo can physically reach either side of center
    @Override public double minAngle() { return Math.min(-CENTER_POS * radPerPos, (1 - CENTER_POS) * radPerPos); }
    @Override public double maxAngle() { return Math.max(-CENTER_POS * radPerPos, (1 - CENTER_POS) * radPerPos); }
}
