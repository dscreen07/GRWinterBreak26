package org.firstinspires.ftc.teamcode.drive;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * DRIVE DEBUG: find out exactly which drive direction is wrong.
 *
 * Put the robot on the floor with at least 3 feet of room on every side.
 *
 * Gamepad 1, HOLD a button to drive in ONE direction at 30% power:
 *   dpad up       forward          dpad down     backward
 *   dpad left     strafe left      dpad right    strafe right
 *   left bumper   turn left        right bumper  turn right
 *   (nothing held: normal driving with the sticks)
 *
 * While a button is held, the screen shows:
 *   EXPECTED   what that button should do
 *   MEASURED   which way Pedro says the robot moved since you pressed it
 *   RESULT     OK, or which switch in TeleOpDrive to flip
 *
 * ALSO WATCH THE ROBOT. If the robot really goes the right way but MEASURED
 * says the opposite, the drive is fine and the ODOMETRY is wrong: fix the
 * Pinpoint pod directions in pedro/Constants.java instead (run Pedro's tuners).
 *
 * WHEELS section (bottom of the screen): for each wheel, the POWER it is told
 * to use and the CURRENT (amps) it draws.
 *   - Power near 0          -> that wheel isn't being told to move (software/config).
 *   - Power NOT 0, wheel not turning, current HIGH (several amps)
 *                           -> the motor is STALLED: something stops it
 *                              (two motors linked by a belt/chain fighting each
 *                              other, a jammed wheel, or two motors on one port).
 *                              Stop the test so the motors don't overheat.
 *   - Strafing: front and back wheels on the SAME side should get OPPOSITE
 *     powers (one +, one -). That's normal for mecanum.
 */
@TeleOp(name = "Drive Debug", group = "test")
public class DriveDebug extends OpMode {

    /** Power used for the one-direction tests (0 to 1). Keep it low. */
    public static double TEST_POWER = 0.3;
    /** Drive motor names. Must match pedro/Constants.java (drivetrainConfig). */
    public static String FRONT_LEFT = "fL", FRONT_RIGHT = "fR", BACK_LEFT = "bL", BACK_RIGHT = "bR";
    /** A motor told to move but drawing more than this many amps is probably stalled. */
    public static double STALL_AMPS = 4.0;

    /** The robot has to move at least this much before RESULT is shown (inches / degrees). */
    public static double MIN_MOVE_IN = 2.0;
    public static double MIN_TURN_DEG = 10.0;

    private enum Test { NONE, FORWARD, BACKWARD, LEFT, RIGHT, TURN_LEFT, TURN_RIGHT }

    private Follower follower;
    private TeleOpDrive drive;
    private DcMotorEx fl, fr, bl, br;   // only READ here (power, current); Pedro does the driving
    private Test test = Test.NONE;
    private Pose testStart;
    private String lastResult = "(hold a dpad button or bumper)";

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));
        drive = new TeleOpDrive(follower);
        fl = hardwareMap.get(DcMotorEx.class, FRONT_LEFT);
        fr = hardwareMap.get(DcMotorEx.class, FRONT_RIGHT);
        bl = hardwareMap.get(DcMotorEx.class, BACK_LEFT);
        br = hardwareMap.get(DcMotorEx.class, BACK_RIGHT);
        telemetry.addLine("Room on every side? Press START, then hold dpad / bumpers.");
        telemetry.update();
    }

    @Override
    public void start() {
        drive.resetFieldForward();
    }

    @Override
    public void loop() {
        Test pressed = whichTest();

        // A new test starts: remember where the robot was
        if (pressed != test) {
            test = pressed;
            testStart = follower.pose();
        }

        switch (test) {
            case FORWARD:    drive.driveExact(TEST_POWER, 0, 0); break;
            case BACKWARD:   drive.driveExact(-TEST_POWER, 0, 0); break;
            case LEFT:       drive.driveExact(0, TEST_POWER, 0); break;
            case RIGHT:      drive.driveExact(0, -TEST_POWER, 0); break;
            case TURN_LEFT:  drive.driveExact(0, 0, TEST_POWER); break;
            case TURN_RIGHT: drive.driveExact(0, 0, -TEST_POWER); break;
            default:         drive.update(gamepad1); break;   // normal stick driving
        }

        follower.update();

        // ---- What actually happened, in the ROBOT's own directions ----
        Pose now = follower.pose();
        telemetry.addData("TEST", test == Test.NONE ? "none (sticks drive normally)" : test.toString());

        if (test != Test.NONE && testStart != null) {
            double dx = now.x() - testStart.x();
            double dy = now.y() - testStart.y();
            double h = testStart.heading();
            // Turn the field movement into "how far forward / left did the robot go"
            double movedFwd = dx * Math.cos(h) + dy * Math.sin(h);
            double movedLeft = -dx * Math.sin(h) + dy * Math.cos(h);
            double turnedDeg = Math.toDegrees(wrap(now.heading() - h));

            telemetry.addData("EXPECTED", expected(test));
            telemetry.addData("MEASURED", "forward %.1f in   left %.1f in   turned %.0f deg (+ = left)",
                    movedFwd, movedLeft, turnedDeg);
            lastResult = result(test, movedFwd, movedLeft, turnedDeg);
        }
        telemetry.addData("RESULT", lastResult);
        telemetry.addLine();
        telemetry.addData("pose (x, y, heading)", "%.1f, %.1f, %.0f deg",
                now.x(), now.y(), Math.toDegrees(now.heading()));
        drive.addTelemetry(telemetry);

        // ---- Each wheel: what it's told to do, and how hard it's working ----
        telemetry.addLine();
        telemetry.addLine("WHEELS   power (told)   current (amps)");
        wheelLine("front left ", fl);
        wheelLine("front right", fr);
        wheelLine("back left  ", bl);
        wheelLine("back right ", br);
        telemetry.update();
    }

    private void wheelLine(String name, DcMotorEx m) {
        double power = m.getPower();
        double amps = m.getCurrent(CurrentUnit.AMPS);
        String note = "";
        if (Math.abs(power) < 0.02 && test != Test.NONE) note = "  <- told NOT to move";
        else if (Math.abs(power) >= 0.02 && amps > STALL_AMPS) note = "  <- STALLED? (high current)";
        telemetry.addData(name, "%+.2f   %.1f A%s", power, amps, note);
    }

    @Override
    public void stop() {
        drive.stop();
    }

    private Test whichTest() {
        if (gamepad1.dpad_up) return Test.FORWARD;
        if (gamepad1.dpad_down) return Test.BACKWARD;
        if (gamepad1.dpad_left) return Test.LEFT;
        if (gamepad1.dpad_right) return Test.RIGHT;
        if (gamepad1.left_bumper) return Test.TURN_LEFT;
        if (gamepad1.right_bumper) return Test.TURN_RIGHT;
        return Test.NONE;
    }

    private static String expected(Test t) {
        switch (t) {
            case FORWARD:    return "forward goes UP";
            case BACKWARD:   return "forward goes DOWN (negative)";
            case LEFT:       return "left goes UP";
            case RIGHT:      return "left goes DOWN (negative)";
            case TURN_LEFT:  return "turned goes UP";
            case TURN_RIGHT: return "turned goes DOWN (negative)";
            default:         return "";
        }
    }

    /** Compare what happened with what should have happened. */
    private static String result(Test t, double fwd, double left, double turnedDeg) {
        switch (t) {
            case FORWARD:
            case BACKWARD: {
                double want = (t == Test.FORWARD) ? 1 : -1;
                if (Math.abs(fwd) < MIN_MOVE_IN && Math.abs(left) < MIN_MOVE_IN)
                    return "keep holding... (not moved yet)";
                if (Math.abs(left) > Math.abs(fwd)) return "WRONG: it STRAFED. Motor names or ports are mixed up (check pedro/Constants.java)";
                return fwd * want > 0 ? "OK" : "BACKWARDS: set INVERT_FORWARD = true in TeleOpDrive";
            }
            case LEFT:
            case RIGHT: {
                double want = (t == Test.LEFT) ? 1 : -1;
                if (Math.abs(fwd) < MIN_MOVE_IN && Math.abs(left) < MIN_MOVE_IN)
                    return "keep holding... (not moved yet)";
                if (Math.abs(fwd) > Math.abs(left)) return "WRONG: it drove FORWARD/BACK. Motor directions are mixed up (check pedro/Constants.java)";
                return left * want > 0 ? "OK" : "BACKWARDS: set INVERT_STRAFE = true in TeleOpDrive";
            }
            case TURN_LEFT:
            case TURN_RIGHT: {
                double want = (t == Test.TURN_LEFT) ? 1 : -1;
                if (Math.abs(turnedDeg) < MIN_TURN_DEG) return "keep holding... (not turned yet)";
                return turnedDeg * want > 0 ? "OK" : "BACKWARDS: set INVERT_TURN = true in TeleOpDrive";
            }
            default:
                return "";
        }
    }

    /** Keep an angle between -180 and +180 degrees (in radians). */
    private static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
