package org.firstinspires.ftc.teamcode.drive;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * TeleOp driving through Pedro Pathing.
 *
 * WHY PEDRO DRIVES IN TELEOP:
 *   The turret aims using follower.pose() (where Pedro thinks the robot is).
 *   Pedro only keeps that position correct while it is running, so TeleOp
 *   drives THROUGH Pedro (follower.manual) instead of setting the drive
 *   motors directly. Never set the drive motors anywhere else in TeleOp,
 *   or two pieces of code will fight over them.
 *
 * HOW A STICK BECOMES A WHEEL COMMAND (each step shows on telemetry):
 *   1. RAW STICKS     gamepad values. Careful: pushing a stick UP gives a NEGATIVE y.
 *   2. DRIVER         converted to forward / left / counter-clockwise, all + = that direction.
 *   3. AFTER FIXES    deadband (ignore tiny stick drift), invert switches, slow mode.
 *   4. FIELD CENTRIC  (only if on) rotated by the robot's heading.
 *   5. SENT TO PEDRO  follower.manual(forward, strafeLeft, turnCCW). Robot-centric.
 *
 * PEDRO'S DIRECTIONS (same as Pedro's own Localization Test):
 *   forward    + = drive forward
 *   strafe     + = slide LEFT
 *   turn       + = turn LEFT (counter-clockwise)
 *
 * IF THE ROBOT GOES THE WRONG WAY:
 *   Run "Drive Debug" first. It tests one direction at a time and tells you
 *   which INVERT_ switch below to flip. Flip ONE switch, redeploy, test again.
 *
 * USE IT IN A TELEOP:
 *   init():  drive = new TeleOpDrive(follower);
 *   loop():  drive.update(gamepad1);        // BEFORE follower.update()
 *            follower.update();
 *            drive.addTelemetry(telemetry);
 *
 * BUTTONS (gamepad 1):
 *   left stick      drive / strafe
 *   right stick X   turn
 *   Y               switch robot centric <-> field centric
 *   back (share)    field centric: "forward" = the way the robot faces right now
 *   R3 (press right stick)   slow mode on / off
 */
public class TeleOpDrive {

    // ===================== SETTINGS =====================

    /** Flip one of these if that direction is backwards. Run "Drive Debug" to find out which. */
    public static boolean INVERT_FORWARD = false;
    public static boolean INVERT_STRAFE = false;
    public static boolean INVERT_TURN = false;

    /** Stick values smaller than this count as 0, so a slightly off-center stick doesn't creep. */
    public static double STICK_DEADBAND = 0.05;

    /** Speed while slow mode is on (0 to 1). R3 turns slow mode on and off. */
    public static double SLOW_MODE_SCALE = 0.35;

    /** Turning speed compared to driving (0 to 1). Lower it if turning feels too twitchy. */
    public static double TURN_SCALE = 1.0;

    /** true = start in field centric. false = start in robot centric. */
    public static boolean START_FIELD_CENTRIC = true;

    // ===================== STATE =====================

    private final Follower follower;
    private boolean fieldCentric = START_FIELD_CENTRIC;
    /** Heading (radians) that counts as "forward" for field centric. */
    private double forwardHeading = 0.0;
    private boolean lastY = false;
    private boolean lastR3 = false;

    // Each step, saved for telemetry
    private double rawLX, rawLY, rawRX;
    private double driverFwd, driverLeft, driverTurn;
    private double fixedFwd, fixedLeft, fixedTurn;
    private double sentFwd, sentLeft, sentTurn;
    private boolean slow;

    public TeleOpDrive(Follower follower) {
        this.follower = follower;
        // Until the driver presses BACK, field-centric "forward" is the robot's
        // heading when TeleOp starts.
        forwardHeading = follower.pose().heading();
    }

    /** Read the gamepad and send the drive command to Pedro. Call every loop, BEFORE follower.update(). */
    public void update(Gamepad gp) {
        // ---- Buttons ----
        if (gp.y && !lastY) fieldCentric = !fieldCentric;
        lastY = gp.y;
        if (gp.back) resetFieldForward();
        if (gp.right_stick_button && !lastR3) slow = !slow;   // R3 = slow mode on / off
        lastR3 = gp.right_stick_button;

        // ---- 1. Raw sticks ----
        rawLX = gp.left_stick_x;
        rawLY = gp.left_stick_y;
        rawRX = gp.right_stick_x;

        // ---- 2. Convert to "+ = forward / left / counter-clockwise" ----
        // Stick UP gives negative y, so minus makes UP = +forward.
        // Stick RIGHT gives +x, so minus makes LEFT = +strafe (Pedro's direction).
        // Stick RIGHT gives +x, so minus makes LEFT = +turn (counter-clockwise).
        driverFwd = -rawLY;
        driverLeft = -rawLX;
        driverTurn = -rawRX;

        // ---- 3. Deadband, invert switches, slow mode ----
        double scale = slow ? SLOW_MODE_SCALE : 1.0;
        fixedFwd = deadband(driverFwd) * (INVERT_FORWARD ? -1 : 1) * scale;
        fixedLeft = deadband(driverLeft) * (INVERT_STRAFE ? -1 : 1) * scale;
        fixedTurn = deadband(driverTurn) * (INVERT_TURN ? -1 : 1) * scale * TURN_SCALE;

        // ---- 4. Field centric: rotate by how far the robot has turned ----
        if (fieldCentric) {
            double turned = follower.pose().heading() - forwardHeading;
            double cos = Math.cos(turned), sin = Math.sin(turned);
            sentFwd = fixedFwd * cos + fixedLeft * sin;
            sentLeft = -fixedFwd * sin + fixedLeft * cos;
        } else {
            sentFwd = fixedFwd;
            sentLeft = fixedLeft;
        }
        sentTurn = fixedTurn;

        // ---- 5. Send to Pedro ----
        follower.manual(sentFwd, sentLeft, sentTurn);
    }

    /**
     * Send an exact command, skipping the gamepad (used by "Drive Debug").
     * Same directions as Pedro: + = forward, + = left, + = counter-clockwise.
     * The INVERT_ switches still apply, so you can test a flip before keeping it.
     */
    public void driveExact(double forward, double strafeLeft, double turnCCW) {
        sentFwd = forward * (INVERT_FORWARD ? -1 : 1);
        sentLeft = strafeLeft * (INVERT_STRAFE ? -1 : 1);
        sentTurn = turnCCW * (INVERT_TURN ? -1 : 1);
        follower.manual(sentFwd, sentLeft, sentTurn);
    }

    public void stop() {
        sentFwd = sentLeft = sentTurn = 0;
        follower.manual(0, 0, 0);
    }

    /** Field centric: the way the robot faces right now becomes "forward". */
    public void resetFieldForward() {
        forwardHeading = follower.pose().heading();
    }

    /** Field centric: set "forward" to a known field heading (radians), for example per alliance. */
    public void setFieldForward(double headingRad) {
        forwardHeading = headingRad;
    }

    public boolean isSlow() { return slow; }
    public boolean isFieldCentric() { return fieldCentric; }
    public void setFieldCentric(boolean on) { fieldCentric = on; }

    /** Every step from stick to Pedro, so you can see exactly where a direction goes wrong. */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("DRIVE mode", "%s%s", fieldCentric ? "FIELD centric" : "ROBOT centric",
                slow ? "  (SLOW)" : "");
        telemetry.addData("DRIVE 1 raw sticks  LX LY RX", "%.2f  %.2f  %.2f", rawLX, rawLY, rawRX);
        telemetry.addData("DRIVE 2 driver  fwd left ccw", "%.2f  %.2f  %.2f", driverFwd, driverLeft, driverTurn);
        telemetry.addData("DRIVE 3 after fixes", "%.2f  %.2f  %.2f", fixedFwd, fixedLeft, fixedTurn);
        telemetry.addData("DRIVE 5 sent to Pedro", "%.2f  %.2f  %.2f", sentFwd, sentLeft, sentTurn);
        if (fieldCentric) {
            telemetry.addData("DRIVE heading / field fwd (deg)", "%.0f / %.0f",
                    Math.toDegrees(follower.pose().heading()), Math.toDegrees(forwardHeading));
        }
        if (INVERT_FORWARD || INVERT_STRAFE || INVERT_TURN) {
            telemetry.addData("DRIVE inverted", "%s%s%s", INVERT_FORWARD ? "forward " : "",
                    INVERT_STRAFE ? "strafe " : "", INVERT_TURN ? "turn" : "");
        }
    }

    private static double deadband(double v) {
        return Math.abs(v) < STICK_DEADBAND ? 0.0 : v;
    }
}
