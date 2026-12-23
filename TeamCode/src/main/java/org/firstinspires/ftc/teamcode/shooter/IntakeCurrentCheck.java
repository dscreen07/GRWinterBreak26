package org.firstinspires.ftc.teamcode.shooter;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Use this to choose JAM_CURRENT_AMPS (and to check motor directions).
 *
 * Gamepad 1:
 *   left trigger   intake in      right trigger intake reverse
 *   right bumper   transfer forward (NO shooter gate - keep the flywheel OFF or clear)
 *   left bumper    transfer reverse
 *   X              reset peak
 *
 * Run scoring elements through normally and note "Peak". Then jam one on purpose and note
 * the current. Set JAM_CURRENT_AMPS between the two (about normal peak + 1.5 A).
 */
@TeleOp(name = "Intake: Current + Direction Check", group = "Shooter Tuning")
@Disabled
public class IntakeCurrentCheck extends LinearOpMode {
    @Override
    public void runOpMode() {
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        double peak = 0;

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
            if (intake.getMode() == Intake.Mode.IN) peak = Math.max(peak, amps);
            if (gamepad1.x) peak = 0;

            telemetry.addData("Intake mode", intake.getMode());
            telemetry.addData("Intake current", "%.2f A", amps);
            telemetry.addData("Peak (while IN)", "%.2f A", peak);
            telemetry.addData("Suggested JAM_CURRENT_AMPS", "%.1f (normal peak + 1.5)", peak + 1.5);
            telemetry.update();
        }
    }
}
