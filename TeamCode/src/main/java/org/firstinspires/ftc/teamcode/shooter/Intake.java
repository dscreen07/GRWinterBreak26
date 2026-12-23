package org.firstinspires.ftc.teamcode.shooter;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Intake subsystem with optional automatic unjam.
 *
 *   intake.in();  intake.reverse();  intake.stop();
 *   intake.update();   // EVERY loop
 */
public class Intake {
    public enum Mode { STOPPED, IN, REVERSE }

    private final DcMotorEx motor;
    private final ElapsedTime currentTimer = new ElapsedTime();
    private final ElapsedTime jamTimer = new ElapsedTime();
    private final ElapsedTime unjamTimer = new ElapsedTime();

    private Mode mode = Mode.STOPPED;
    private double amps = 0.0;
    private boolean overCurrent = false;
    private boolean unjamming = false;
    private int jamCount = 0;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, IntakeTransferConstants.INTAKE_MOTOR);
        motor.setDirection(IntakeTransferConstants.INTAKE_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // BRAKE so scoring elements don't roll back out when the intake stops.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void in() { if (mode != Mode.IN) { mode = Mode.IN; resetJam(); } }
    public void reverse() { mode = Mode.REVERSE; resetJam(); }
    public void stop() { mode = Mode.STOPPED; resetJam(); }

    public void update() {
        double jamAmps = IntakeTransferConstants.JAM_CURRENT_AMPS;

        // Read current only when needed, and not every loop (it slows the loop).
        if (jamAmps > 0 && mode == Mode.IN
                && currentTimer.seconds() >= IntakeTransferConstants.CURRENT_READ_PERIOD_SEC) {
            currentTimer.reset();
            amps = motor.getCurrent(CurrentUnit.AMPS);
        }

        double power;
        if (unjamming) {
            power = -IntakeTransferConstants.INTAKE_REVERSE_POWER;
            if (unjamTimer.seconds() >= IntakeTransferConstants.JAM_REVERSE_SEC) {
                unjamming = false;
                resetJam();
            }
        } else {
            switch (mode) {
                case IN:
                    power = IntakeTransferConstants.INTAKE_POWER;
                    if (jamAmps > 0) {
                        if (amps > jamAmps) {
                            if (!overCurrent) { overCurrent = true; jamTimer.reset(); }
                            else if (jamTimer.seconds() >= IntakeTransferConstants.JAM_TIME_SEC) {
                                unjamming = true;
                                jamCount++;
                                unjamTimer.reset();
                                power = -IntakeTransferConstants.INTAKE_REVERSE_POWER;
                            }
                        } else {
                            overCurrent = false;
                        }
                    }
                    break;
                case REVERSE:
                    power = -IntakeTransferConstants.INTAKE_REVERSE_POWER;
                    break;
                default:
                    power = 0.0;
            }
        }
        motor.setPower(power);
    }

    private void resetJam() { overCurrent = false; amps = 0.0; }

    public Mode getMode() { return mode; }
    public boolean isUnjamming() { return unjamming; }
    public int getJamCount() { return jamCount; }
    /** Last current reading (only updated while intaking with jam detection ON). */
    public double getAmps() { return amps; }
    /** Direct current read for tuning JAM_CURRENT_AMPS. Slow - don't call every loop in a match. */
    public double readAmpsNow() { return motor.getCurrent(CurrentUnit.AMPS); }
}
