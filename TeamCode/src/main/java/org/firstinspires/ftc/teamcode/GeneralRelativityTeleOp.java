package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;   // Pedro 3.x
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.biobuzz.AimTestTeleOp;
import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants;
import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants.Cell;
import org.firstinspires.ftc.teamcode.biobuzz.HiveTracker;
import org.firstinspires.ftc.teamcode.biobuzz.MotorTurretActuator;
import org.firstinspires.ftc.teamcode.biobuzz.Turret;
import org.firstinspires.ftc.teamcode.biobuzz.VisionRelocalizer;
import org.firstinspires.ftc.teamcode.drive.TeleOpDrive;
import org.firstinspires.ftc.teamcode.flower.FlowerArm;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.shooter.Intake;
import org.firstinspires.ftc.teamcode.shooter.Shooter;
import org.firstinspires.ftc.teamcode.shooter.ShooterConstants;
import org.firstinspires.ftc.teamcode.shooter.Transfer;

/**
 * General Relativity TeleOp: Pedro driving (field or robot centric), turret that aims
 * at your alliance's HIVE by itself, Limelight position corrections, shooter, intake,
 * transfer and flower arm. All on ONE gamepad.
 *
 * ============================== BEFORE START (INIT) ==============================
 *   X               switch alliance RED <-> BLUE (Auto's choice carries over)
 *   Nothing moves during INIT.
 *
 * ============================== CONTROLS ==============================
 * Driving:
 *   left stick      drive / strafe
 *   right stick X   turn
 *   Y               switch field centric <-> robot centric (2 rumble blips = field, 1 = robot)
 *   back (share)    reset field-centric "forward": point the robot away from you first
 *   R3 (press right stick)   slow mode on / off
 *
 * Scoring (the turret aims by itself):
 *   left trigger    intake in (hold)
 *   right trigger   SHOOT (hold) - feeds only when the wheel is at speed AND the turret is on target
 *   right bumper    transfer forward (hold) - waits for the wheel, but NOT the turret (backup if
 *                   the turret has a problem)
 *   left bumper     transfer reverse (hold)
 *   A               shooter on / off
 *   dpad up         FAR target
 *   dpad down       NEAR target
 *   The gamepad rumbles once each time the shooter AND turret become ready.
 *
 * HIVE (if the Limelight hasn't seen which cell is up):
 *   X               your audience-side CELL is UP
 *   B               your far CELL is UP
 *
 * Flower:
 *   L3 (press left stick)    flower arm down (deployed) / up (stowed)
 *
 * FREE BUTTONS you can still use: dpad left, dpad right, start (options).
 *
 * ============================== WHERE THE ROBOT STARTS ==============================
 *   After Auto: TeleOp continues from where Auto ended (position, alliance, turret zero).
 *   Practice without Auto: start at START_X / START_Y in AimTestTeleOp, facing heading 90.
 *   The heading is read from the HIVE tags during INIT (the robot must see a tag).
 *
 * ============================== HOW THIS FILE IS LAID OUT ==============================
 *   1. INIT   - create each part of the robot once, and pick the alliance (before Start).
 *   2. LOOP   - runs over and over, many times a second, until the match ends:
 *               a. read buttons
 *               b. update the shooter FIRST (it refreshes sensor readings for the loop)
 *               c. drive, odometry, Limelight
 *               d. turret aim
 *               e. intake + transfer + flower
 *               f. telemetry
 *   3. STOP   - turn everything off.
 *
 * RULES FOR THE LOOP:
 *   - Never use sleep() or a while-loop that waits inside the main loop. The
 *     robot stops driving and the shooter stops being controlled while it waits.
 *   - Every update() call must run every time through the loop.
 */
@TeleOp(name = "General Relativity TeleOp", group = "Competition")
public class GeneralRelativityTeleOp extends LinearOpMode {

    /** The turret must point this close (degrees) to the hive before right trigger feeds. */
    public static double AIM_TOLERANCE_DEG = 3.0;

    /**
     * Field centric "forward" for each alliance: the field heading (degrees) that points
     * AWAY from your drive team. Measure it: stand at that alliance's station, point the robot
     * straight away from you, and read "pose" heading on telemetry.
     * Double.NaN = not measured yet: "forward" is the way the robot faces when you press START
     * (after Auto, that's the way Auto left it, so press BACK to reset).
     */
    public static double RED_FORWARD_DEG = Double.NaN;
    public static double BLUE_FORWARD_DEG = Double.NaN;

    @Override
    public void runOpMode() {
        // ======================= 1. INIT =======================
        // Create each part of the robot once. Nothing moves here.
        // >>> ADD NEW MECHANISMS HERE (example: Lift lift = new Lift(hardwareMap);)
        Follower follower = Constants.create(hardwareMap);
        boolean fromAuto = PoseStorage.pose != null;
        if (fromAuto) {
            follower.setPose(PoseStorage.pose);   // continue from where Auto ended
            PoseStorage.pose = null;              // use it once: a second TeleOp run starts fresh
        } else {
            follower.setPose(new Pose(AimTestTeleOp.START_X, AimTestTeleOp.START_Y, Math.toRadians(90)));
        }
        TeleOpDrive drive = new TeleOpDrive(follower);

        Shooter shooter = new Shooter(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        FlowerArm flower = new FlowerArm(hardwareMap);   // starts STOWED (up) at Start

        // Turret: keeps its zero from Auto. Without Auto, it homes right after START,
        // so place it at its tape mark.
        MotorTurretActuator turretMotor = new MotorTurretActuator(hardwareMap, "turret", "turretHome");
        Turret turret = new Turret(turretMotor);

        // HIVE state + Limelight. Starting the camera doesn't move anything.
        // >>> TODO set from match setup: the CELL pointing at a FLOWER starts DOWN, the other is UP.
        HiveTracker hives = new HiveTracker(Cell.RED_FAR, Cell.BLUE_FAR);
        VisionRelocalizer vision = new VisionRelocalizer(hardwareMap.get(Limelight3A.class, "limelight"), hives);
        vision.start(0);

        // Settings that change while driving.
        boolean shooterOn = false;
        boolean far = true;

        // "last" values remember if a button was already held last loop.
        // That lets one press = one toggle, instead of toggling 50 times a second.
        // >>> FOR A NEW TOGGLE BUTTON, add a "last" value here (example: boolean lastDpadLeft = false;)
        boolean lastA = false, lastL3 = false, lastXInit = false;
        boolean wasReady = false;
        boolean wasFieldCentric = drive.isFieldCentric();

        // ---- Waiting for Start: pick the alliance with X. Only buttons and the camera are read. ----
        double hSumCos = 0, hSumSin = 0;
        int hCount = 0;
        while (opModeInInit()) {
            if (gamepad1.x && !lastXInit) Alliance.current = Alliance.current.other();
            lastXInit = gamepad1.x;
            telemetry.addData("Alliance", "%s   (press X to change)", Alliance.current);

            if (fromAuto) {
                telemetry.addLine("Continuing from where Auto ended.");
            } else {
                // Practice start: average the heading from the HIVE tags
                double h = vision.estimateHeading(AimTestTeleOp.START_X, AimTestTeleOp.START_Y);
                if (!Double.isNaN(h)) { hSumCos += Math.cos(h); hSumSin += Math.sin(h); hCount++; }
                telemetry.addData("Start heading from tags", hCount > 0
                        ? String.format("%.1f deg (%d frames)", Math.toDegrees(Math.atan2(hSumSin, hSumCos)), hCount)
                        : "no tag seen: using 90");
                telemetry.addLine("Turret at its tape mark? It homes right after Start.");
            }
            telemetry.update();
        }
        if (isStopRequested()) return;

        if (!fromAuto && hCount > 0) {
            follower.setPose(new Pose(AimTestTeleOp.START_X, AimTestTeleOp.START_Y, Math.atan2(hSumSin, hSumCos)));
        }
        double forwardDeg = Alliance.current == Alliance.RED ? RED_FORWARD_DEG : BLUE_FORWARD_DEG;
        if (Double.isNaN(forwardDeg)) drive.resetFieldForward();
        else drive.setFieldForward(Math.toRadians(forwardDeg));

        // ======================= 2. LOOP =======================
        while (opModeIsActive()) {
            long now = System.currentTimeMillis();

            // ---- a. Buttons ----
            // Toggle pattern: "pressed now AND not pressed last loop" = one fresh press.
            // (Y, back and R3 are read inside drive.update.)
            if (gamepad1.a && !lastA) shooterOn = !shooterOn;
            if (gamepad1.left_stick_button && !lastL3) flower.toggle();   // L3
            lastA = gamepad1.a;
            lastL3 = gamepad1.left_stick_button;

            // Hold-type buttons (do something every loop while held) don't need a "last" value.
            if (gamepad1.dpad_up) far = true;
            if (gamepad1.dpad_down) far = false;
            if (gamepad1.x) hives.setUp(Alliance.current == Alliance.RED ? Cell.RED_AUD : Cell.BLUE_AUD, now);
            if (gamepad1.b) hives.setUp(Alliance.current == Alliance.RED ? Cell.RED_FAR : Cell.BLUE_FAR, now);

            // >>> ADD NEW BUTTONS HERE. Example toggle on dpad left:
            //     if (gamepad1.dpad_left && !lastDpadLeft) { ...do something once... }
            //     lastDpadLeft = gamepad1.dpad_left;

            // ---- b. Shooter: MUST update first (it refreshes sensor readings for this loop) ----
            double target = far ? ShooterConstants.TARGET_FAR : ShooterConstants.TARGET_NEAR;
            shooter.setTargetTps(shooterOn ? target : 0);
            shooter.update();

            // ---- c. Drive (through Pedro), odometry, Limelight ----
            drive.update(gamepad1);            // BEFORE follower.update()
            follower.update();
            vision.update(follower, now);
            if (drive.isFieldCentric() != wasFieldCentric) {
                gamepad1.rumbleBlips(drive.isFieldCentric() ? 2 : 1);   // 2 blips = field, 1 = robot
                wasFieldCentric = drive.isFieldCentric();
            }

            // ---- d. Turret: aim at your alliance's UP cell every loop ----
            Cell hiveTarget = hives.upCell(Alliance.current.hive());
            turret.aim(follower.pose(), follower.velocity().omega,
                    FieldConstants.openingX(hiveTarget), FieldConstants.openingY(hiveTarget));
            boolean turretReady = turretMotor.isHomed() && !turretMotor.zeroSuspect && !turret.clamped
                    && Math.abs(Math.toDegrees(turret.targetAngle - turret.currentAngle())) < AIM_TOLERANCE_DEG;

            // ---- e. Intake + transfer + flower ----
            boolean intaking = gamepad1.left_trigger > 0.5;
            if (intaking) intake.in();
            else intake.stop();
            intake.update();

            transfer.requestReverse(gamepad1.left_bumper);
            transfer.requestManualForward(gamepad1.right_bumper);
            transfer.requestFeed(shooterOn && gamepad1.right_trigger > 0.5 && turretReady);
            transfer.update(shooter, intaking);

            flower.update();

            // >>> UPDATE NEW MECHANISMS HERE, every loop (example: lift.update();)

            // Rumble once when the wheel is at speed AND the turret is on target.
            boolean ready = shooter.isReady() && turretReady;
            if (ready && !wasReady) gamepad1.rumble(150);
            wasReady = ready;

            // ---- f. Telemetry (shows on the Driver Hub screen) ----
            Pose p = follower.pose();
            telemetry.addData("Alliance / aiming at", "%s / %s", Alliance.current, hiveTarget);
            telemetry.addData("Drive", "%s%s", drive.isFieldCentric() ? "FIELD centric" : "ROBOT centric",
                    drive.isSlow() ? "  (SLOW)" : "");
            telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Shooter", "%s  %s  %.0f / %.0f tps",
                    shooterOn ? "ON" : "off", far ? "FAR" : "NEAR",
                    shooter.getVelocityTps(), shooter.controller.getTarget());
            telemetry.addData("Turret", turretMotor.zeroSuspect ? "POSITION LOST: restart the OpMode"
                    : !turretMotor.isHomed() ? (turretMotor.homingFailed ? "HOMING FAILED" : "homing...")
                    : turret.clamped ? "out of range: turn the robot"
                    : String.format("%.1f / %.1f deg", Math.toDegrees(turret.targetAngle),
                            Math.toDegrees(turret.currentAngle())));
            telemetry.addData("Ready to shoot", ready ? "YES" : "no");
            telemetry.addData("Battery", "%.2f V", shooter.getBatteryVolts());
            telemetry.addData("Intake", intake.getMode());
            telemetry.addData("Transfer", transfer.getState());
            telemetry.addData("Flower", flower.isDeployed() ? "DOWN (deployed)" : "up (stowed)");
            telemetry.addData("Limelight", "tags %d, %s", vision.lastTagsUsed, vision.lastReject);
            // >>> ADD TELEMETRY FOR NEW MECHANISMS HERE
            telemetry.update();
        }

        // ======================= 3. STOP =======================
        // >>> STOP NEW MECHANISMS HERE TOO
        drive.stop();
        shooter.stop();
        shooter.update();
        intake.stop();
        intake.update();
    }
}
