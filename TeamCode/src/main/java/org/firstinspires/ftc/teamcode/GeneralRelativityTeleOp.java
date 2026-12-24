package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;   // Pedro 3.x
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.auto.PollenCounter;
import org.firstinspires.ftc.teamcode.auto.PollenSensors;
import org.firstinspires.ftc.teamcode.auto.TipGuard;
import org.firstinspires.ftc.teamcode.biobuzz.AimTestTeleOp;
import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants;
import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants.Cell;
import org.firstinspires.ftc.teamcode.biobuzz.HiveTracker;
import org.firstinspires.ftc.teamcode.biobuzz.MotorTurretActuator;
import org.firstinspires.ftc.teamcode.biobuzz.Turret;
import org.firstinspires.ftc.teamcode.biobuzz.VisionRelocalizer;
import org.firstinspires.ftc.teamcode.drive.TeleOpDrive;
import org.firstinspires.ftc.teamcode.flower.FlowerArm;
import org.firstinspires.ftc.teamcode.lights.IndicatorLights;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.shooter.Intake;
import org.firstinspires.ftc.teamcode.shooter.Shooter;
import org.firstinspires.ftc.teamcode.shooter.ShooterConstants;
import org.firstinspires.ftc.teamcode.shooter.ShotCounter;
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
 *   left trigger    intake in (hold) - stops by itself at 4 pollen (rule G407), with one long rumble
 *   right trigger   SHOOT (hold) - feeds only when the wheel is at speed AND the turret is on target
 *                   Shoots whatever is loaded, 1 to 4. It never waits for 4 pollen.
 *                   Hold left trigger too: it moves the next pollen up. It doesn't collect again until
 *                   you let go of right trigger, or the robot is empty (rule G407).
 *   right bumper    transfer forward (hold) - waits for the wheel, but NOT the turret (backup if
 *                   the turret has a problem)
 *   left bumper     transfer AND intake reverse (hold) - always works, even at 4 pollen
 *   A               shooter on / off
 *   dpad up         FAR target
 *   dpad down       NEAR target
 *   dpad right      4-pollen limit off / on (use it if a pollen sensor fails). Both lights blink white twice.
 *   The gamepad rumbles once each time the shooter AND turret become ready.
 *
 * HIVE (if the Limelight hasn't seen which cell is up):
 *   X               your audience-side CELL is UP
 *   B               your far CELL is UP
 *
 * Flower:
 *   L3 (press left stick)    flower arm down (deployed) / up (stowed)
 *
 * FREE BUTTONS you can still use: dpad left, start (options).
 *
 * ============================== LIGHTS ==============================
 *   ledHive    violet = your FAR cell is up, orange = your AUDIENCE cell is up
 *              blinking white = not sure: the camera hasn't seen it lately (look, then press X or B)
 *   ledShoot   off = flywheel off, yellow = not ready yet, green = ready: right trigger will shoot
 *              blinking = 4 pollen held: stop collecting. You can shoot any time, with 1 to 4.
 *
 * ============================== WHERE THE ROBOT STARTS ==============================
 *   After Auto: TeleOp continues from where Auto ended (position, alliance, turret zero, which
 *   cells are up, and the estimated weight in your cell).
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
 *               e. intake (with the 4-pollen limit) + transfer + flower
 *               f. lights and telemetry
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
        ShotCounter shots = new ShotCounter();           // notices each shot
        PollenSensors sensors = new PollenSensors(hardwareMap);
        PollenCounter pollen = new PollenCounter(sensors);   // the same 4-pollen counting as Auto
        FlowerArm flower = new FlowerArm(hardwareMap);   // starts STOWED (up) at Start

        IndicatorLights lights = new IndicatorLights(hardwareMap);   // dark until START

        // Turret: keeps its zero from Auto. Without Auto, it homes right after START,
        // so place it just before the homing switch.
        MotorTurretActuator turretMotor = new MotorTurretActuator(hardwareMap, "turret", "turretHome");
        Turret turret = new Turret(turretMotor);

        // HIVE state + Limelight. Starting the camera doesn't move anything.
        // After Auto: the hive may have tipped, so continue with the cells Auto saw.
        // Without Auto (practice): the cells that start UP, from the competition manual (Figure 10-2): red's is
        // on the audience side, blue's on the far side. (Red was RED_FAR until 2026-12-23.)
        HiveTracker hives = fromAuto ? new HiveTracker(PoseStorage.redUp, PoseStorage.blueUp)
                : new HiveTracker(Cell.RED_AUD, Cell.BLUE_FAR);
        VisionRelocalizer vision = new VisionRelocalizer(hardwareMap.get(Limelight3A.class, "limelight"), hives);
        vision.start(0);
        TipGuard tipGuard = new TipGuard();   // only for "Pollen to tip" on the screen: it never stops you from shooting

        // Settings that change while driving.
        boolean shooterOn = false;
        boolean far = true;
        boolean limitOn = true;       // the 4-pollen limit: D-pad right turns it off if a sensor fails
        double lastWheelTarget = 0;

        // "last" values remember if a button was already held last loop.
        // That lets one press = one toggle, instead of toggling 50 times a second.
        // >>> FOR A NEW TOGGLE BUTTON, add a "last" value here (example: boolean lastDpadLeft = false;)
        boolean lastA = false, lastL3 = false, lastXInit = false, lastDpadRight = false;
        boolean wasReady = false;
        boolean wasFull = false;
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
                telemetry.addLine(MotorTurretActuator.placementTip());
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

        // How much pollen did Auto leave in the robot? (This only reads the sensors.)
        shooter.readOnly();
        sensors.update();
        pollen.countFromSensors();
        tipGuard.continueFrom(hives.upCell(Alliance.current.hive()),
                fromAuto ? PoseStorage.cellGrams : TipGuard.START_CELL_G);

        // ======================= 2. LOOP =======================
        while (opModeIsActive()) {
            long now = System.currentTimeMillis();

            // ---- a. Buttons ----
            // Toggle pattern: "pressed now AND not pressed last loop" = one fresh press.
            // (Y, back and R3 are read inside drive.update.)
            if (gamepad1.a && !lastA) shooterOn = !shooterOn;
            if (gamepad1.left_stick_button && !lastL3) flower.toggle();   // L3
            if (gamepad1.dpad_right && !lastDpadRight && sensors.working()) {
                limitOn = !limitOn;
                pollen.countFromSensors();   // pollen may have come in while nobody was counting
                lights.blinkBothTwice();
            }
            lastA = gamepad1.a;
            lastDpadRight = gamepad1.dpad_right;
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
            double wheelTarget = shooterOn ? target : 0;
            shooter.setTargetTps(wheelTarget);
            shooter.update();
            sensors.update();
            // A new target also makes the wheel "too slow" for a moment. That isn't a shot.
            if (wheelTarget != lastWheelTarget) shots.reset();
            lastWheelTarget = wheelTarget;
            boolean shotLeft = shots.shotJustLeft(shooter);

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
            boolean turretReady = turretMotor.isHomed() && !turretMotor.zeroSuspect
                    && Math.abs(turret.aimErrorDeg()) < AIM_TOLERANCE_DEG;
            tipGuard.update(hiveTarget);   // the other cell is up now? The hive tipped, so start again from empty
            if (shotLeft) tipGuard.pollenFired(now / 1000.0);

            // ---- e. Intake + transfer + flower ----
            boolean wantIntake = gamepad1.left_trigger > 0.5;
            boolean reversing = gamepad1.left_bumper;   // always works, even at 4 pollen

            // Never hold more than 4 pollen (rule G407). Without working sensors there's no limit: count yourself.
            boolean limiting = limitOn && sensors.working();
            if (limiting) {
                pollen.setShooting(gamepad1.right_trigger > 0.5 || gamepad1.right_bumper);   // no collecting while shooting
                if (shotLeft) pollen.pollenShot();
                pollen.checkMissedShot(transfer.getState() == Transfer.State.FEEDING);
                if (reversing) pollen.countFromSensors();   // pollen may be leaving
                else pollen.setWanted(wantIntake);
                pollen.update();
            }
            boolean full = limiting && pollen.isFull();
            if (full && !wasFull) gamepad1.rumble(600);     // long rumble: stop collecting
            wasFull = full;

            boolean intaking = wantIntake && !reversing && (!limiting || pollen.mayIntake());
            boolean pushingOut = limiting && pollen.isPushingOut();   // in case a 5th got in behind the 4th
            if (reversing || pushingOut) intake.reverse();
            else if (intaking) intake.in();
            else intake.stop();
            intake.update();

            transfer.requestReverse(reversing);
            transfer.requestManualForward(gamepad1.right_bumper);
            transfer.requestFeed(shooterOn && gamepad1.right_trigger > 0.5 && turretReady);
            transfer.update(shooter, intaking);

            flower.update();

            // >>> UPDATE NEW MECHANISMS HERE, every loop (example: lift.update();)

            // Rumble once when the wheel is at speed AND the turret is on target.
            boolean ready = shooter.isReady() && turretReady;
            if (ready && !wasReady) gamepad1.rumble(150);
            wasReady = ready;

            // ---- f. Lights, then telemetry (shows on the Driver Hub screen) ----
            lights.showHive(hiveTarget == Cell.RED_FAR || hiveTarget == Cell.BLUE_FAR,
                    hives.knownAgoSec(Alliance.current.hive(), now));
            lights.showShooter(shooterOn, ready, full);
            lights.update();

            Pose p = follower.pose();
            telemetry.addData("Alliance / aiming at", "%s / %s", Alliance.current, hiveTarget);
            telemetry.addData("Drive", "%s%s", drive.isFieldCentric() ? "FIELD centric" : "ROBOT centric",
                    drive.isSlow() ? "  (SLOW)" : "");
            telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Shooter", "%s  %s  %.0f / %.0f tps",
                    shooterOn ? "ON" : "off", far ? "FAR" : "NEAR",
                    shooter.getVelocityTps(), shooter.controller.getTarget());
            telemetry.addData("Turret", !turretMotor.isHomed() || turretMotor.zeroSuspect ? turretMotor.status()
                    : String.format("%.1f / %.1f deg", Math.toDegrees(turret.targetAngle),
                            Math.toDegrees(turret.currentAngle())));
            telemetry.addData("Ready to shoot", ready ? "YES" : "no");
            telemetry.addData("Pollen to tip", "about %d (estimate, counts only your shots)", tipGuard.pollenToTip());
            telemetry.addData("Battery", "%.2f V", shooter.getBatteryVolts());
            telemetry.addData("Intake", intake.getMode());
            telemetry.addData("Transfer", transfer.getState());
            telemetry.addData("4-pollen limit", !sensors.working() ? "OFF: sensors not installed, count yourself"
                    : !limitOn ? "OFF (D-pad right = on), count yourself"
                    : full ? "ON: 4 HELD, stop collecting" : "ON, room for more");
            if (sensors.looksWrong(wantIntake, full)) {
                telemetry.addLine("CHECK THE POLLEN SENSORS: B sees pollen but A doesn't. D-pad right = limit off");
            }
            telemetry.addData("Flower", flower.isDeployed() ? "DOWN (deployed)" : "up (stowed)");
            if (!lights.missing().isEmpty()) telemetry.addData("Lights", lights.missing());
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
        lights.off();
    }
}
