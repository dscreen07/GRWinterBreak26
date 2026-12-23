package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Find CENTER_POS, SERVO_RANGE_DEG and REVERSED for ServoTurretActuator without redeploying.
 *
 *   D-pad up / down     : nudge servo position + / -   (step shown on screen)
 *   Left bumper         : toggle step size  0.01 <-> 0.001
 *   X                   : go to position 0.0   (one end)
 *   B                   : go to position 1.0   (other end)
 *   Y                   : go to position 0.5
 *
 * Write down the numbers shown, then put them in ServoTurretActuator.
 * Only the turret servo is driven; the drivetrain does nothing.
 */
@TeleOp(name = "BIOBUZZ Turret Servo Calibration", group = "test")
public class TurretServoCalibration extends OpMode {
    private Servo servo;
    private double pos = 0.5;
    private double step = 0.01;
    private boolean lastUp, lastDown, lastLb;

    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, "turret");
        telemetry.addLine("Press START. Turret will move to 0.5.");
    }

    @Override
    public void start() { servo.setPosition(pos); }

    @Override
    public void loop() {
        if (gamepad1.dpad_up && !lastUp)     pos += step;
        if (gamepad1.dpad_down && !lastDown) pos -= step;
        if (gamepad1.left_bumper && !lastLb) step = (step == 0.01) ? 0.001 : 0.01;
        if (gamepad1.x) pos = 0.0;
        if (gamepad1.b) pos = 1.0;
        if (gamepad1.y) pos = 0.5;
        lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down; lastLb = gamepad1.left_bumper;

        pos = Math.max(0, Math.min(1, pos));
        servo.setPosition(pos);

        telemetry.addData("servo position", "%.3f", pos);
        telemetry.addData("step (left bumper toggles)", "%.3f", step);
        telemetry.addLine();
        telemetry.addLine("1. Nudge until the turret points straight forward -> CENTER_POS");
        telemetry.addLine("2. X then B: measure degrees the turret turns -> SERVO_RANGE_DEG");
        telemetry.addLine("3. D-pad UP from center: seen from above, does it turn");
        telemetry.addLine("   counterclockwise?  yes -> REVERSED = false,  no -> REVERSED = true");
        telemetry.update();
    }
}
