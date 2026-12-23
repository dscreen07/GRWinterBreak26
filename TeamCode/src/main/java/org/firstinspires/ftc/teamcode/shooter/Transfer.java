package org.firstinspires.ftc.teamcode.shooter;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Transfer: moves scoring elements (pollen or nectar) into the flywheel.
 *
 * The important rule: it only FEEDS while the shooter says isReady().
 * After each shot the wheel dips, isReady() goes false, the transfer stops,
 * the wheel recovers, isReady() goes true, the next scoring element goes in. That keeps
 * every shot at the same wheel speed even when the battery is low - it just
 * waits a little longer between shots.
 *
 *   transfer.requestFeed(gamepad1.right_trigger > 0.5);
 *   transfer.update(shooter, intakeRunning);   // EVERY loop, after shooter.update()
 */
public class Transfer {
    public enum State { IDLE, WAITING_FOR_SHOOTER, FEEDING, MANUAL_FORWARD, INDEXING, REVERSE }

    private final DcMotorEx motor;
    private boolean feedRequested = false;
    private boolean reverseRequested = false;
    private boolean manualForwardRequested = false;
    private State state = State.IDLE;

    public Transfer(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, IntakeTransferConstants.TRANSFER_MOTOR);
        motor.setDirection(IntakeTransferConstants.TRANSFER_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // BRAKE so it stops instantly when the shooter stops being ready -
        // coasting would push half a scoring element into a slow wheel.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /** Hold true while the driver wants to shoot. */
    public void requestFeed(boolean feed) { feedRequested = feed; }

    /** Hold true to back scoring elements out (unjam). Overrides everything. */
    public void requestReverse(boolean rev) { reverseRequested = rev; }

    /**
     * Hold true to run the transfer forward by hand.
     * Shooter OFF: runs freely (for moving scoring elements up / clearing the transfer).
     * Shooter ON:  still waits for READY, so a hand-fed shot is never fired
     *              into a slow wheel.
     */
    public void requestManualForward(boolean fwd) { manualForwardRequested = fwd; }

    /**
     * @param shooter       used for the READY gate
     * @param intakeRunning true while the intake is pulling scoring elements in (for optional indexing)
     */
    public void update(Shooter shooter, boolean intakeRunning) {
        double power;
        if (reverseRequested) {
            state = State.REVERSE;
            power = -IntakeTransferConstants.TRANSFER_REVERSE_POWER;
        } else if (feedRequested) {
            if (shooter.isReady()) {
                state = State.FEEDING;
                power = IntakeTransferConstants.TRANSFER_FEED_POWER;
            } else {
                state = State.WAITING_FOR_SHOOTER;
                power = 0.0;
            }
        } else if (manualForwardRequested) {
            boolean shooterOn = shooter.controller.getTarget() != 0;
            if (!shooterOn) {
                state = State.MANUAL_FORWARD;
                power = IntakeTransferConstants.TRANSFER_MANUAL_POWER;
            } else if (shooter.isReady()) {
                state = State.FEEDING;
                power = IntakeTransferConstants.TRANSFER_MANUAL_POWER;
            } else {
                state = State.WAITING_FOR_SHOOTER;
                power = 0.0;
            }
        } else if (intakeRunning && IntakeTransferConstants.TRANSFER_INDEX_POWER > 0) {
            state = State.INDEXING;
            power = IntakeTransferConstants.TRANSFER_INDEX_POWER;
        } else {
            state = State.IDLE;
            power = 0.0;
        }
        motor.setPower(power);
    }

    /** Run the transfer directly (no READY gate). For testing only. */
    public void setRawPower(double power) { motor.setPower(power); }

    public State getState() { return state; }
}
