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
 * Telemetry also records the switch zone: the tick count where the switch turns on and off
 * on the last pass, and its center.
 *
 * MEASURE GEAR_RATIO: turn the turret the SAME way past the switch at least 2 times (by hand is fine).
 * From one pass to the next is exactly one turret turn, so
 *   ticks per turn / motor ticks per rev = GEAR_RATIO.
 * More turns = a more exact number. Turning back past the switch starts the count again.
 * Then put it in MotorTurretActuator and set GEAR_RATIO_CONFIRMED = true.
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

    // Measuring one full turn (raw encoder ticks, so pressing A doesn't disturb it)
    private int lastPos = 0;
    private int moveDir = 0;             // which way the turret moved last: +1 left, -1 right
    private int enterDir = 0;            // which way it was moving when it reached the switch
    private int enterPos = 0;
    private int passDir = 0;             // direction of the passes being counted
    private double firstCenter = 0, lastCenter = 0;
    private int turns = 0;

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
        lastPos = motor.getCurrentPosition();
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
        int pos = motor.getCurrentPosition();
        if (pos != lastPos) moveDir = pos > lastPos ? 1 : -1;
        lastPos = pos;
        int ticks = pos - zeroOffset;
        motor.setPower(cmd);

        boolean raw = home.getState();
        if (raw != lastRaw) {
            boolean nowPresent = MotorTurretActuator.HOME_ACTIVE_LOW ? !raw : raw;
            if (nowPresent) {
                zoneEnter = ticks;
                enterDir = moveDir;
                enterPos = pos;
            } else {
                zoneExit = ticks;
                // Only count it if the turret went all the way across, not in and back out.
                if (enterDir != 0 && moveDir == enterDir) countPass((enterPos + pos) / 2.0);
                enterDir = 0;
            }
        }
        lastRaw = raw;

        double ticksPerTurretRev = MotorTurretActuator.MOTOR_TICKS_PER_REV * MotorTurretActuator.GEAR_RATIO;
        telemetry.addData("motor power", powered ? String.format("ON  cmd %.2f", cmd) : "OFF (turn by hand)");
        telemetry.addData("encoder ticks (A = zero here)", ticks);
        telemetry.addData("turret deg (from ticks)", "%.1f", ticks * 360.0 / ticksPerTurretRev);
        telemetry.addData("switch raw getState()", raw);
        telemetry.addData("at the switch (per HOME_ACTIVE_LOW)", MotorTurretActuator.HOME_ACTIVE_LOW ? !raw : raw);
        if (zoneEnter != Integer.MIN_VALUE && zoneExit != Integer.MIN_VALUE) {
            double widthDeg = Math.abs(zoneExit - zoneEnter) * 360.0 / ticksPerTurretRev;
            telemetry.addData("switch zone enter / exit / center", "%d / %d / %.0f", zoneEnter, zoneExit, (zoneEnter + zoneExit) / 2.0);
            telemetry.addData("switch zone width (deg)", "%.1f", widthDeg);
        }
        telemetry.addLine();
        if (turns > 0) {
            double ticksPerTurn = Math.abs(lastCenter - firstCenter) / turns;
            telemetry.addData("full turns measured", "%d  (%s)", turns, passDir > 0 ? "left" : "right");
            telemetry.addData("ticks per turret turn", "%.1f", ticksPerTurn);
            telemetry.addData("MEASURED GEAR_RATIO", "%.4f", ticksPerTurn / MotorTurretActuator.MOTOR_TICKS_PER_REV);
        } else {
            telemetry.addLine("GEAR_RATIO: turn the SAME way past the switch 2 or more times");
        }
        telemetry.addData("GEAR_RATIO in the code", "%.4f  (%s)", MotorTurretActuator.GEAR_RATIO,
                MotorTurretActuator.GEAR_RATIO_CONFIRMED ? "confirmed" : "PLACEHOLDER");
        telemetry.update();
    }

    /** The turret went all the way over the switch. Two passes in a row the same way = one full turn. */
    private void countPass(double center) {
        if (moveDir == passDir) {
            turns++;
        } else {
            passDir = moveDir;   // first pass this way: start counting from here
            firstCenter = center;
            turns = 0;
        }
        lastCenter = center;
    }
}
