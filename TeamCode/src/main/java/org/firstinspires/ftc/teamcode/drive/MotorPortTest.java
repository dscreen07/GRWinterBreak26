package org.firstinspires.ftc.teamcode.drive;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * MOTOR PORT TEST: drives the four drive motors DIRECTLY, with no Pedro and
 * no drive code in between. Use it to tell a HARDWARE problem (wiring, hub
 * port) from a SOFTWARE problem (Pedro / drive code).
 *
 * PUT THE ROBOT ON BLOCKS so the wheels can spin freely.
 *
 * Gamepad 1, HOLD:
 *   Y  front left      B  front right
 *   X  back left       A  back right
 *   (hold LEFT BUMPER at the same time to spin the other direction)
 *
 *   dpad right   RIGHT side strafe pattern: front right +, back right -
 *   dpad left    LEFT side strafe pattern:  front left +,  back left -
 *   dpad up      all four +  (same direction)
 *
 * For each motor the screen shows:
 *   power     what it is told           current   amps it draws
 *   velocity  how fast the encoder says it turns (0 = not turning,
 *             or no encoder cable plugged in)
 *
 * WHAT IT MEANS:
 *   dpad right WORKS here (both right wheels spin, current > 0)
 *      -> the hardware is fine. The problem is in software: send the Drive
 *         Debug numbers for strafing.
 *   dpad right FAILS here (told power, no current, wheels still)
 *      -> HARDWARE. Swap the front-right motor to a different port (and
 *         update the configuration), then test again. If the problem moves
 *         with the port, that hub port is faulty.
 *
 * Motors are set to FORWARD here on purpose: this tests the raw ports, not
 * the robot's driving directions.
 */
@TeleOp(name = "Motor Port Test", group = "test")
public class MotorPortTest extends OpMode {

    /** Must match pedro/Constants.java (drivetrainConfig). */
    public static String FRONT_LEFT = "fL", FRONT_RIGHT = "fR", BACK_LEFT = "bL", BACK_RIGHT = "bR";
    public static double TEST_POWER = 0.3;

    private DcMotorEx fl, fr, bl, br;

    @Override
    public void init() {
        fl = setUp(FRONT_LEFT);
        fr = setUp(FRONT_RIGHT);
        bl = setUp(BACK_LEFT);
        br = setUp(BACK_RIGHT);
        telemetry.addLine("Robot on blocks? Press START, then hold buttons.");
        telemetry.update();
    }

    private DcMotorEx setUp(String name) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
        m.setDirection(DcMotorSimple.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // power goes straight to the motor
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }

    @Override
    public void loop() {
        double p = gamepad1.left_bumper ? -TEST_POWER : TEST_POWER;
        double pfl = 0, pfr = 0, pbl = 0, pbr = 0;
        String test = "none";

        if (gamepad1.dpad_right) { pfr = TEST_POWER; pbr = -TEST_POWER; test = "RIGHT side strafe pattern (FR +, BR -)"; }
        else if (gamepad1.dpad_left) { pfl = TEST_POWER; pbl = -TEST_POWER; test = "LEFT side strafe pattern (FL +, BL -)"; }
        else if (gamepad1.dpad_up) { pfl = pfr = pbl = pbr = TEST_POWER; test = "all four +"; }
        else {
            if (gamepad1.y) { pfl = p; test = "front left"; }
            if (gamepad1.b) { pfr = p; test = "front right"; }
            if (gamepad1.x) { pbl = p; test = "back left"; }
            if (gamepad1.a) { pbr = p; test = "back right"; }
        }

        fl.setPower(pfl);
        fr.setPower(pfr);
        bl.setPower(pbl);
        br.setPower(pbr);

        telemetry.addData("TEST", test);
        telemetry.addLine();
        telemetry.addLine("motor        power   current   velocity   hub / port");
        line("front left ", fl);
        line("front right", fr);
        line("back left  ", bl);
        line("back right ", br);
        telemetry.update();
    }

    private void line(String name, DcMotorEx m) {
        double power = m.getPower();
        double amps = m.getCurrent(CurrentUnit.AMPS);
        String flag = (Math.abs(power) > 0.05 && amps < 0.1) ? "  <- NO CURRENT" : "";
        telemetry.addData(name, "%+.2f   %.2f A   %6.0f   %s  port %d%s",
                power, amps, m.getVelocity(), m.getConnectionInfo(), m.getPortNumber(), flag);
    }

    @Override
    public void stop() {
        fl.setPower(0);
        fr.setPower(0);
        bl.setPower(0);
        br.setPower(0);
    }
}
