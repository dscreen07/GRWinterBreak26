package org.firstinspires.ftc.teamcode.biobuzz;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;  // Pedro 3.x
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.drive.TeleOpDrive;
import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants.Cell;
import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants.Hive;
import org.firstinspires.ftc.teamcode.pedro.Constants;   // Pedro 3 Quickstart location

/**
 * GR
 * Bring-up OpMode. Build order:
 *   1. VISION_APPLY = false: drive around, compare odometry to vision residual in telemetry.
 *      Fix axis/sign bugs until residual stays small everywhere tags are visible.
 *   2. VISION_APPLY = true: corrections on.
 *   3. Turret aims continuously at the alliance's UP CELL opening.
 */
@TeleOp(name = "BIOBUZZ Aim Test", group = "test")
public class AimTestTeleOp extends OpMode {
    public static boolean VISION_APPLY = true;
    // Alliance: press X during INIT to switch (see Alliance.java). No redeploy needed.
    private boolean lastXInit = false;
    /** Tape-measured start position: inside face of the wall + 0.4 in. Heading is found from the tags. */
    public static double START_X = 47.5 + 0.4, START_Y = 4.198 + 0.4;   // comp bot start (odometry center from red-side / audience tile edges)
    /** true = take the start heading from the tags (robot must see a HIVE tag during init). */
    public static boolean HEADING_FROM_TAGS = true;   // start heading from the HIVE tags (CAM_YAW_DEG calibrated)
    private double tagHeading = Double.NaN;
    private double hSumCos = 0, hSumSin = 0; private int hCount = 0;   // average over init frames
    /** true = test bot (Axon servo), false = comp bot (1150 rpm motor). */
    public static boolean TEST_BOT_SERVO = false;
    /** true = show every drive step (stick -> Pedro) on telemetry. Turn on when debugging driving. */
    public static boolean SHOW_DRIVE_DEBUG = false;

    private Follower follower;
    private TeleOpDrive drive;   // all driving goes through this (see drive/TeleOpDrive.java)
    private HiveTracker hives;
    private VisionRelocalizer vision;
    private Turret turret;
    private TurretActuator turretAct;
    private long lastLoopNs = 0;
    // Live gain tuning on gamepad2 (motor turret only)
    private static final String[] GAINS = {"kS", "kP", "kD", "kV", "MAX_POWER", "HOME_ANGLE"};
    private int gainSel = 0;
    private boolean g2Up, g2Down, g2Left, g2Right;
    // Fixed test angles on gamepad2 (overrides aiming): Y = 0, X = +45 left, B = -45 right, A = +90 left, right bumper = back to aiming
    private double testAngleDeg = Double.NaN;
    private double loopMsAvg = 0, loopMsMax = 0;

    @Override
    public void init() {
        // Bulk caching: one read per hub per loop instead of one per sensor call
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(90)));   // heading replaced at start() if HEADING_FROM_TAGS
        drive = new TeleOpDrive(follower);

        // The cells that start UP, from the competition manual (Figure 10-2): red's is on the audience side,
        // blue's on the far side. (Red was RED_FAR until 2026-12-23.)
        hives = new HiveTracker(Cell.RED_AUD, Cell.BLUE_FAR);

        Limelight3A ll = hardwareMap.get(Limelight3A.class, "limelight");
        vision = new VisionRelocalizer(ll, hives);
        vision.applyCorrections = VISION_APPLY;   // false: compute + report, but don't move the pose
        vision.start(0);

        MotorTurretActuator.forgetHome();   // turret was placed by hand: always home fresh here
        TurretActuator act = TEST_BOT_SERVO
                ? new ServoTurretActuator(hardwareMap, "turret", null)   // pass "turretFeedback" if the Axon feedback wire is on an analog port
                : new MotorTurretActuator(hardwareMap, "turret", "turretHome");   // "turretHome" = homing switch digital port name
        turret = new Turret(act);
        turretAct = act;
    }

    @Override
    public void init_loop() {
        if (gamepad1.x && !lastXInit) Alliance.current = Alliance.current.other();
        lastXInit = gamepad1.x;
        telemetry.addData("Alliance", "%s   (press X to change)", Alliance.current);
        {   // always show the tag-based heading; it is only USED at start() if HEADING_FROM_TAGS
            double h = vision.estimateHeading(START_X, START_Y);
            if (!Double.isNaN(h)) {
                hSumCos += Math.cos(h); hSumSin += Math.sin(h); hCount++;
                tagHeading = Math.atan2(hSumSin, hSumCos);
            }
            telemetry.addData("start heading from tags (deg)", "%.1f  (%d frames)", Math.toDegrees(tagHeading), hCount);
            telemetry.addData("heading used at START", HEADING_FROM_TAGS ? "from tags" : "90 (square start)");
            if (!TEST_BOT_SERVO) telemetry.addLine(MotorTurretActuator.placementTip());
            telemetry.addLine("Keep the robot still. Press START when the heading is steady.");
            telemetry.update();
        }
    }

    @Override
    public void start() {
        if (HEADING_FROM_TAGS && !Double.isNaN(tagHeading)) {
            follower.setPose(new Pose(START_X, START_Y, tagHeading));
        }
        // Field centric: the way the robot faces at START = "forward" (BACK button re-sets it).
        drive.resetFieldForward();
    }

    @Override
    public void loop() {
        long now = System.currentTimeMillis();
        long ns = System.nanoTime();
        if (lastLoopNs != 0) {
            double ms = (ns - lastLoopNs) / 1e6;
            loopMsAvg = loopMsAvg == 0 ? ms : 0.95 * loopMsAvg + 0.05 * ms;   // smoothed
            loopMsMax = Math.max(loopMsMax * 0.999, ms);                       // slowly decaying peak
        }
        lastLoopNs = ns;

        // Driving: sticks -> Pedro. Gamepad 1: Y = field/robot centric, BACK = reset field forward,
        // R3 = slow mode. Wrong direction? Run the "Drive Debug" OpMode.
        drive.update(gamepad1);
        // Manual HIVE override for your alliance: X = audience CELL up, B = far CELL up
        if (gamepad1.x) hives.setUp(Alliance.current == Alliance.RED ? Cell.RED_AUD : Cell.BLUE_AUD, now);
        if (gamepad1.b) hives.setUp(Alliance.current == Alliance.RED ? Cell.RED_FAR : Cell.BLUE_FAR, now);

        if (!TEST_BOT_SERVO) tuneGains();

        follower.update();                 // 1. odometry
        vision.update(follower, now);      // 2. vision correction + hive state

        Cell target = hives.upCell(Alliance.current.hive());
        if (gamepad2.y) testAngleDeg = 0;
        if (gamepad2.x) testAngleDeg = 45;
        if (gamepad2.b) testAngleDeg = -45;
        if (gamepad2.a) testAngleDeg = 90;
        if (gamepad2.right_bumper) testAngleDeg = Double.NaN;
        if (Double.isNaN(testAngleDeg)) {
            turret.aim(follower.pose(), follower.velocity().omega,
                FieldConstants.openingX(target), FieldConstants.openingY(target));
        } else {
            turretAct.setAngle(Math.toRadians(testAngleDeg), 0);   // fixed test angle, relative to robot forward
            turret.targetAngle = Math.toRadians(testAngleDeg);
        }   // 3. aim

        Pose p = follower.pose();
        telemetry.addData("loop time (ms) avg / peak", "%.1f / %.1f", loopMsAvg, loopMsMax);
        if (SHOW_DRIVE_DEBUG) drive.addTelemetry(telemetry);
        else telemetry.addData("drive", drive.isFieldCentric() ? "FIELD centric" : "ROBOT centric");
        telemetry.addData("pose", "%.1f, %.1f, %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("tags used", vision.lastTagsUsed);
        telemetry.addData("raw tag (id fwd left up, in)", "%d  %.1f  %.1f  %.1f",
                vision.rawId, vision.rawFwd, vision.rawLeft, vision.rawUp);
        telemetry.addData("raw tag tx (deg, 0 = centered)", "%.1f", vision.rawTx);
        telemetry.addData("camera space (right down out, in)", "%.1f  %.1f  %.1f", vision.camRight, vision.camDown, vision.camOut);
        telemetry.addData("vision pose (in)", "%.1f, %.1f", vision.visionX, vision.visionY);
        telemetry.addData("vision residual (in)", "%.2f", vision.lastResidual);
        telemetry.addData("DIAG vision (ungated)", "%.1f, %.1f  off by %.1f in", vision.diagX, vision.diagY, vision.diagResidual);
        telemetry.addData("DIAG last reject", vision.lastReject);
        telemetry.addData("correction applied", vision.lastApplied);
        telemetry.addData("red up / blue up", "%s / %s", hives.upCell(Hive.RED), hives.upCell(Hive.BLUE));
        telemetry.addData("turret target / actual", "%.1f° / %.1f°",
                Math.toDegrees(turret.targetAngle), Math.toDegrees(turret.currentAngle()));
        if (turretAct instanceof MotorTurretActuator) {
            MotorTurretActuator m = (MotorTurretActuator) turretAct;
            telemetry.addData("turret mode", Double.isNaN(testAngleDeg) ? "AIMING at HIVE" : String.format("TEST ANGLE %.0f deg (RB = back to aiming)", testAngleDeg));
            telemetry.addData("TUNE (gamepad2)", "> %s <   kS %.3f  kP %.4f  kD %.5f  kV %.5f  max %.2f",
                    GAINS[gainSel], MotorTurretActuator.kS, MotorTurretActuator.kP, MotorTurretActuator.kD,
                    MotorTurretActuator.kV, MotorTurretActuator.MAX_POWER);
            telemetry.addData("HOME_ANGLE (deg)", "%.2f", Math.toDegrees(MotorTurretActuator.HOME_ANGLE));
            telemetry.addData("turret status", m.status());
            telemetry.addData("re-zeros / last correction (deg)", "%d / %.1f", m.zeroCount, m.lastCorrectionDeg);
            telemetry.addData("POSITION LOST / mismatch (deg)", m.zeroSuspect
                    ? String.format("YES - turret stopped, restart to re-home  (%.1f)", m.lastFalseTriggerDeg) : "no");
        }
        telemetry.update();
    }

    /** gamepad2: D-pad left/right = pick gain, D-pad up/down = raise/lower it. Values reset on redeploy: write them down. */
    private void tuneGains() {
        if (gamepad2.dpad_right && !g2Right) gainSel = (gainSel + 1) % GAINS.length;
        if (gamepad2.dpad_left && !g2Left)   gainSel = (gainSel + GAINS.length - 1) % GAINS.length;
        int dir = (gamepad2.dpad_up && !g2Up) ? 1 : (gamepad2.dpad_down && !g2Down) ? -1 : 0;
        g2Right = gamepad2.dpad_right; g2Left = gamepad2.dpad_left; g2Up = gamepad2.dpad_up; g2Down = gamepad2.dpad_down;
        if (dir == 0) return;
        switch (gainSel) {
            case 0: MotorTurretActuator.kS = Math.max(0, MotorTurretActuator.kS + dir * 0.01); break;
            case 1: MotorTurretActuator.kP = Math.max(0, MotorTurretActuator.kP + dir * 0.0005); break;
            case 2: MotorTurretActuator.kD = Math.max(0, MotorTurretActuator.kD + dir * 0.00005); break;
            case 3: MotorTurretActuator.kV = Math.max(0, MotorTurretActuator.kV + dir * 0.0001); break;
            case 4: MotorTurretActuator.MAX_POWER = Math.min(1, Math.max(0.1, MotorTurretActuator.MAX_POWER + dir * 0.05)); break;
            case 5: MotorTurretActuator.HOME_ANGLE += dir * Math.toRadians(0.5); break;   // D-pad UP turns the turret RIGHT
        }
    }
}
