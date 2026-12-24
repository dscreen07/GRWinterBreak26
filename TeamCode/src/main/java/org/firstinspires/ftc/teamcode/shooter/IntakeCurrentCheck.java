package org.firstinspires.ftc.teamcode.shooter;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Use this to choose JAM_CURRENT_AMPS (and to check motor directions).
 *
 * Gamepad 1:
 *   left trigger   intake in      right trigger intake reverse
 *   right bumper   transfer forward (NO shooter gate - keep the flywheel OFF or clear)
 *   left bumper    transfer reverse
 *   X              reset peak
 *
 * Use a full battery and keep hands clear. Press X before each test, then write down:
 *   A. NORMAL: about 10 pickups, one pollen at a time. Write down "Peak".
 *   B. FULL:   4 pollen in, intake on for 1 second. Write down "Peak".
 *   C. JAMMED: wedge a pollen so it can't move BEFORE you press the trigger. Hold it 1 to 2 seconds at
 *              most (a stopped motor gets hot). Write down the steady "Intake current", not the peak.
 * JAM_CURRENT_AMPS = halfway between C and the higher of A and B.
 * If C isn't at least 3 A above both, leave it at 0 (off): it would stop normal pickups.
 */
@TeleOp(name = "Intake: Current + Direction Check", group = "Shooter Tuning")
public class IntakeCurrentCheck extends LinearOpMode {
    @Override
    public void runOpMode() {
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        double peak = 0;
        ElapsedTime sinceStart = new ElapsedTime();   // since the intake was last off

        telemetry.addLine("Flywheel is NOT controlled here. Keep it stopped.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.right_trigger > 0.5) intake.reverse();
            else if (gamepad1.left_trigger > 0.5) intake.in();
            else intake.stop();
            intake.update();

            if (gamepad1.right_bumper) transfer.setRawPower(IntakeTransferConstants.TRANSFER_FEED_POWER);
            else if (gamepad1.left_bumper) transfer.setRawPower(-IntakeTransferConstants.TRANSFER_REVERSE_POWER);
            else transfer.setRawPower(0);

            double amps = intake.readAmpsNow();
            // Every motor uses a lot of current for a moment as it starts. That isn't a jam, so skip the first 0.5 s.
            if (intake.getMode() != Intake.Mode.IN) sinceStart.reset();
            else if (sinceStart.seconds() > 0.5) peak = Math.max(peak, amps);
            if (gamepad1.x) peak = 0;

            telemetry.addData("Intake mode", intake.getMode());
            telemetry.addData("Intake current", "%.2f A", amps);
            telemetry.addData("Peak (while IN, after 0.5 s)", "%.2f A", peak);
            telemetry.addLine("X = reset peak. How to use the numbers: see the top of IntakeCurrentCheck.java");
            telemetry.update();
        }
    }
}
