package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;

/**
 * Motor turret bring-up, BEFORE any closed loop. Launcher off.
 *
 * Stage A (motor UNPOWERED, robot on, OpMode running): turn the turret by hand.
 *   - Read the switch state and encoder ticks.
 * Stage B (powered, gentle): gamepad1 RIGHT STICK X drives the turret open-loop, capped at MAX_POWER.
 *   - Right trigger held = fine control (1/3 power).
 *
 *   A  : zero the encoder here (mark "here" as 0 ticks)
 *   Y  : toggle motor power on/off (starts OFF, so you can turn it by hand)
 *
 * Telemetry also records the magnet zone: the tick count where the switch turns on and off
 * on the last pass, and its center.
 */
@TeleOp(name = "BIOBUZZ Turret Motor Calibration", group = "test")
public class TurretMotorCalibration extends OpMode {
    public static double MAX_POWER = 0.12;   // 1150 rpm motor turns the turret fast: start gentle

    private DcMotorEx motor;
    private DigitalChannel home;
    private boolean powered = false;
    private boolean lastY, lastA;
    private boolean lastRaw;
    private int zoneEnter = Integer.MIN_VALUE, zoneExit = Integer.MIN_VALUE;
    private int zeroOffset = 0;

    @Override
    public void init() {
        MotorTurretActuator.forgetHome();   // this OpMode resets the encoder: any saved zero is wrong now
        motor = hardwareMap.get(DcMotorEx.class, "turret");
        if (MotorTurretActuator.REVERSED) motor.setDirection(DcMotor.Direction.REVERSE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // free to turn by hand
        home = hardwareMap.get(DigitalChannel.class, "turretHome");
        home.setMode(DigitalChannel.Mode.INPUT);
        lastRaw = home.getState();
    }

    @Override
    public void loop() {
        if (gamepad1.y && !lastY) {
            powered = !powered;
            motor.setZeroPowerBehavior(powered ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        }
        if (gamepad1.a && !lastA) zeroOffset = motor.getCurrentPosition();
        lastY = gamepad1.y; lastA = gamepad1.a;

        double cmd = 0;
        if (powered) {
            cmd = -gamepad1.right_stick_x * MAX_POWER;   // stick LEFT = positive power
            if (gamepad1.right_trigger > 0.5) cmd /= 3;
        }
        int ticks = motor.getCurrentPosition() - zeroOffset;
        double ticksPerRevNow = MotorTurretActuator.MOTOR_TICKS_PER_REV * MotorTurretActuator.GEAR_RATIO;
        double degNow = ticks * 360.0 / ticksPerRevNow;
        // Soft limits (only meaningful after pressing A with the launcher FORWARD): block motion past them.
        boolean atMax = degNow >= Math.toDegrees(MotorTurretActuator.MAX_ANGLE);
        boolean atMin = degNow <= Math.toDegrees(MotorTurretActuator.MIN_ANGLE);
        if ((atMax && cmd > 0) || (atMin && cmd < 0)) cmd = 0;
        motor.setPower(cmd);

        boolean raw = home.getState();
        if (raw != lastRaw) {
            boolean nowPresent = MotorTurretActuator.HOME_ACTIVE_LOW ? !raw : raw;
            if (nowPresent) zoneEnter = ticks; else zoneExit = ticks;
        }
        lastRaw = raw;

        double ticksPerTurretRev = MotorTurretActuator.MOTOR_TICKS_PER_REV * MotorTurretActuator.GEAR_RATIO;
        telemetry.addData("motor power", powered ? String.format("ON  cmd %.2f", cmd) : "OFF (turn by hand)");
        telemetry.addData("encoder ticks (A = zero here)", ticks);
        telemetry.addData("soft limit", atMax ? "AT MAX (CCW blocked)" : atMin ? "AT MIN (CW blocked)" : "ok");
        telemetry.addData("turret deg (from ticks)", "%.1f", ticks * 360.0 / ticksPerTurretRev);
        telemetry.addData("switch raw getState()", raw);
        telemetry.addData("magnet present (per HOME_ACTIVE_LOW)", MotorTurretActuator.HOME_ACTIVE_LOW ? !raw : raw);
        if (zoneEnter != Integer.MIN_VALUE && zoneExit != Integer.MIN_VALUE) {
            double widthDeg = Math.abs(zoneExit - zoneEnter) * 360.0 / ticksPerTurretRev;
            telemetry.addData("magnet zone enter / exit / center", "%d / %d / %.0f", zoneEnter, zoneExit, (zoneEnter + zoneExit) / 2.0);
            telemetry.addData("magnet zone width (deg)", "%.1f", widthDeg);
        }
        telemetry.addData("expected ticks per turret rev", "%.0f", ticksPerTurretRev);
        telemetry.update();
    }
}
