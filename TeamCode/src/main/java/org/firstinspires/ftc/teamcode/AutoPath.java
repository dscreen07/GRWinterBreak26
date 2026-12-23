package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.auto.AutoScoring;
import org.firstinspires.ftc.teamcode.auto.PathSafety;
import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants;
import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants.Cell;
import org.firstinspires.ftc.teamcode.biobuzz.HiveTracker;
import org.firstinspires.ftc.teamcode.biobuzz.MotorTurretActuator;
import org.firstinspires.ftc.teamcode.biobuzz.Turret;
import org.firstinspires.ftc.teamcode.biobuzz.VisionRelocalizer;
import org.firstinspires.ftc.teamcode.flower.FlowerArm;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * ============================== HOW THIS AUTO WORKS ==============================
 *
 * BEFORE START (INIT): press X to switch alliance RED <-> BLUE. Nothing moves during INIT.
 *   Place the turret just before the homing switch (the INIT screen says which way it turns).
 *   It homes right after START.
 *   The screen also shows whether path1 is safe (auto/PathSafety.java). An UNSAFE path isn't driven.
 *
 * ORDER (all in autoRoutine()):
 *   1. spin up the flywheel, wait for the turret to aim at your alliance's hive,
 *      then shoot the preloaded scoring elements from the starting spot
 *      (if the turret couldn't home, skip the preloads: it could be pointing anywhere)
 *   2. turn and drive along path1 to the end point, with the intake ON to pick up pollen
 *   3. stop everything at the end of the path (or when PATH1_TIME_LIMIT_SEC runs out)
 * Change PRELOADED and RUN_INTAKE_FOR_PRELOADS just inside the class.
 *
 * Pedro Pathing drives the robot. AutoScoring (auto/AutoScoring.java) runs the
 * shooter, intake and transfer. They work at the same time: the loop at the
 * bottom calls scoring.update() and follower.update() over and over.
 *
 * The STEPS of Auto live in autoRoutine(), inside sequential(...). Steps run
 * one after another, top to bottom.
 *
 * AutoScoring methods you can use in the steps (none of them wait - they start
 * something and return right away):
 *
 *   scoring.spinUpFar()        start the flywheel at the FAR speed
 *   scoring.spinUpNear()       start the flywheel at the NEAR speed
 *   scoring.spinUp(1700)       start the flywheel at any speed (ticks/s)
 *   scoring.isShooterReady()   TRUE when the flywheel is at speed
 *   scoring.shoot(3)           fire 3 scoring elements (only when the wheel is READY)
 *   scoring.shoot(3, true)     same, and run the intake to push them up to the transfer
 *   scoring.shootUntilEmpty(4, true)  same, but stop when the pollen sensors say the robot is empty
 *                              (without sensors, it's the same as shoot(4, true))
 *   scoring.isDoneShooting()   TRUE when those shots are done (or the robot ran out)
 *   scoring.startIntake()      start the intake (runs until stopIntake(), or until the sensors say full)
 *   scoring.stopIntake()       stop the intake
 *   scoring.stopShooter()      stop the flywheel
 *
 * To use them inside sequential(...), wrap them in Ivy commands
 * (from the "Commands" import above):
 *   instant(() -> scoring.spinUpFar())          RUNS a line of code once, then moves on
 *   waitUntil(() -> scoring.isDoneShooting())   WAITS until something is true
 *   waitMs(500)                                 WAITS this many milliseconds
 *   follow(follower, path2())                   DRIVES a path, moves on when it's finished
 *   race(A, B)                                  RUNS A and B together, moves on when ONE finishes
 * Ivy docs: https://pedropathing.com/docs/ivy/utilities-and-decorators
 *
 * TIPS:
 *   - Start the flywheel EARLY (before driving to the shooting spot). It takes
 *     a moment to spin up, so it's ready when the robot arrives.
 *   - Always wait for isShooterReady() before shoot(), and for isDoneShooting()
 *     before driving away.
 *   - To intake while driving: startIntake() right BEFORE follow(...), then
 *     stopIntake() after.
 *   - Don't start the flywheel or any motor before Start.
 *   - The turret aims at the hive on its own, every loop. Before any shoot(), wait
 *     for turretOnTarget() too, like step 1 does.
 *
 * WHAT CARRIES INTO TELEOP: the alliance, the robot's position, and the turret's zero.
 */
@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    // ======================= PRELOAD SETTINGS =======================
    /** How many scoring elements are loaded in the robot at the start. */
    public static int PRELOADED = 4;
    /**
     * true = run the intake while shooting the preloads, to push any that sit
     * in the intake up to the transfer. Set to false if all preloads are
     * already in the transfer.
     */
    public static boolean RUN_INTAKE_FOR_PRELOADS = true;
    /**
     * Safety limit: stop trying to shoot preloads after this many seconds and
     * start driving anyway, so a problem can't use up all of Auto.
     */
    public static double PRELOAD_TIME_LIMIT_SEC = 14.0;   // was 12.0 until 2026-12-23: homing can now use more of it

    // ======================= DRIVE SETTINGS =======================
    /**
     * Safety limit: if path1 takes longer than this many seconds (for example, the robot is
     * blocked), stop the robot and go to the next step. Keep it longer than a normal drive.
     */
    public static double PATH1_TIME_LIMIT_SEC = 8.0;

    // ======================= TURRET SETTINGS =======================
    /** The turret must point this close (degrees) to the hive before shooting. */
    public static double AIM_TOLERANCE_DEG = 3.0;
    /**
     * Longest wait for the turret to home and aim. Made from the homing limit, so Auto never gives up
     * while the turret is still allowed to home. The extra 1.5 seconds is for aiming.
     * After this: shoot anyway if the turret is homed, skip the preloads if it isn't. (Was 4.0 until 2026-12-23)
     */
    public static double TURRET_WAIT_LIMIT_SEC = MotorTurretActuator.HOMING_TIME_LIMIT_SEC + 1.5;

    /**
     * The paths below are drawn for ONE alliance. They are NOT mirrored for the other.
     * >>> Set this to the alliance the start pose and path1 were made for. INIT shows a
     *     warning if you pick the other alliance.
     */
    public static Alliance PATH_ALLIANCE = Alliance.RED;

    private Follower follower;
    private AutoScoring scoring;
    private FlowerArm flower;   // flower mechanism (two servos)
    private Turret turret;
    private MotorTurretActuator turretMotor;
    private HiveTracker hives;
    private VisionRelocalizer vision;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Poses: x, y (inches), heading (degrees).
    private final Pose start = poseFactory.of(55.3601, 6.5306, 180);   // starting spot
    // Heading 180 faces the red side wall, so the robot faces the garden right after launching.
    // The robot doesn't face the hive: the turret aims at it.
    // >>> END POINT. The last number is the heading the robot finishes at.
    //     path1() turns the robot gradually from the start heading (180) to
    //     this heading while it drives, so the intake can face the pollen.
    //     Example: 0 = turn all the way around. Right now it's 180 = no turn.
    private final Pose path1 = poseFactory.of(8.212, 6.0208, 180);

    // Timer for the preload safety limit.
    private final ElapsedTime preloadTimer = new ElapsedTime();
    private boolean preloadsSkipped = false;   // for telemetry
    private String path1Problem = null;        // null = path1 is safe to drive

    // Autonomous routine. Steps run one after another, top to bottom.
    public Command autoRoutine() {
        return sequential(
                // ---- 1. Shoot the preloads from the starting spot (the turret aims at the hive) ----
                // The flywheel can't spin before Start, so the first shot waits for spin-up.
                // shoot() only feeds when the wheel is READY, so every shot leaves at the same speed.
                // >>> Use spinUpNear() instead if the starting spot is a NEAR shot.
                instant(() -> {
                    scoring.spinUpFar();
                    preloadTimer.reset();
                }),
                // The turret homes, then aims at the hive. Wait for it (with a time limit).
                waitUntil(() -> turretOnTarget() || preloadTimer.seconds() > TURRET_WAIT_LIMIT_SEC),
                // conditional(question, A, B) runs A if the answer is yes, B if it's no.
                conditional(() -> turretKnowsAngle(),
                        sequential(
                                instant(() -> scoring.shootUntilEmpty(PRELOADED, RUN_INTAKE_FOR_PRELOADS)),
                                // Wait until all preloads are fired (or the robot is empty),
                                // but never longer than PRELOAD_TIME_LIMIT_SEC.
                                waitUntil(() -> scoring.isDoneShooting()
                                        || preloadTimer.seconds() > PRELOAD_TIME_LIMIT_SEC)),
                        // Not homed: the turret could be pointing anywhere, so don't shoot.
                        instant(() -> preloadsSkipped = true)),
                instant(() -> scoring.stopShooter()),
                // >>> If Auto shoots again later, delete the stopShooter() step above
                //     so the flywheel doesn't have to spin up again.

                // ---- 2. Turn and drive to the end point, intake ON the whole way ----
                // The intake starts first, then follow() drives path1. follow() moves on
                // to the next step when the robot finishes the path.
                // race() runs the drive and a timer together, and moves on when ONE finishes.
                // If the timer wins, follower.stop() is needed: without it, Pedro would keep driving.
                // If the path check found a problem, the robot stays where it is.
                conditional(() -> path1Problem == null,
                        sequential(
                                instant(() -> scoring.startIntake()),
                                race(
                                        follow(follower, path1()),
                                        sequential(
                                                waitMs(PATH1_TIME_LIMIT_SEC * 1000),
                                                instant(() -> follower.stop())))),
                        instant(() -> { })),

                // ---- 3. End of the path: stop the intake, transfer and shooter ----
                instant(() -> scoring.stopAll())

                // >>> TO ADD MORE STEPS: put a comma after the step above, then add them here.
                // Example: intake on the way to a spike mark, come back, shoot 3.
                //
                //   instant(() -> scoring.startIntake()),         // intake ON
                //   follow(follower, path2()),                    // drive while intaking
                //   instant(() -> scoring.stopIntake()),          // intake OFF
                //   instant(() -> scoring.spinUpFar()),           // flywheel starts while driving back
                //   follow(follower, path3()),                    // back to the shooting spot
                //   waitUntil(() -> scoring.isShooterReady()),    // wait for the flywheel
                //   instant(() -> scoring.shoot(3)),              // fire 3
                //   waitUntil(() -> scoring.isDoneShooting()),    // wait until they're out
                //   instant(() -> scoring.stopShooter())
                //
                // Flower arm in a step: instant(() -> flower.deploy())  (down)
                //                       instant(() -> flower.stow())    (up)
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);   // no follower.update() here: nothing may move during INIT

        // Shooter, intake and transfer. Created here, but nothing moves until Start.
        scoring = new AutoScoring(hardwareMap);
        // Flower arm: found here, but it does NOT move during INIT.
        flower = new FlowerArm(hardwareMap);

        // Turret: placed by hand just before the homing switch, so it always homes fresh after START.
        MotorTurretActuator.forgetHome();
        turretMotor = new MotorTurretActuator(hardwareMap, "turret", "turretHome");
        turret = new Turret(turretMotor);

        // HIVE state + Limelight. Starting the camera doesn't move anything.
        // >>> TODO set from match setup: the CELL pointing at a FLOWER starts DOWN, the other is UP.
        hives = new HiveTracker(Cell.RED_FAR, Cell.BLUE_FAR);
        vision = new VisionRelocalizer(hardwareMap.get(Limelight3A.class, "limelight"), hives);
        vision.start(0);

        // Would any part of the robot touch the hive zone or cross the midline? Only math: nothing moves.
        path1Problem = PathSafety.check("path1", path1(), PATH_ALLIANCE, false);
        // Going past a wall is only a warning: the path is still driven.
        String wallWarning = PathSafety.wallWarning("path1", path1(), false);

        // ---- Waiting for Start: pick the alliance with X (only buttons are read here) ----
        boolean lastXInit = false;
        while (opModeInInit()) {
            scoring.readSensorsInInit();
            if (gamepad1.x && !lastXInit) Alliance.current = Alliance.current.other();
            lastXInit = gamepad1.x;
            telemetry.addData("Alliance", "%s   (press X to change)", Alliance.current);
            if (Alliance.current != PATH_ALLIANCE) {
                telemetry.addLine("WARNING: the paths are drawn for " + PATH_ALLIANCE
                        + ". They will drive the " + PATH_ALLIANCE + " route.");
            }
            telemetry.addLine(MotorTurretActuator.placementTip());
            telemetry.addData("Pollen sensors", scoring.getSensorStatus());
            telemetry.addData("Path check", path1Problem == null ? "path1 is safe" : "UNSAFE: " + path1Problem);
            if (wallWarning != null) telemetry.addLine("WALL WARNING: " + wallWarning);
            telemetry.update();
        }
        if (isStopRequested()) return;

        // First thing after Start: stow the flower arm (up), so it's out of the way.
        flower.stow();
        flower.update();

        scoring.checkPreloads(PRELOADED);   // can the pollen sensors see the preloads? If not, use timing
        schedule(autoRoutine());

        while (opModeIsActive()) {
            // Scoring FIRST: it refreshes the sensor readings for this loop.
            scoring.update();
            follower.update();
            vision.update(follower, System.currentTimeMillis());   // Limelight corrections + HIVE state
            Scheduler.execute();
            flower.update();   // keeps the flower arm where the routine wants it

            // Turret: aim at your alliance's UP cell every loop (it homes first)
            Cell targetCell = hives.upCell(Alliance.current.hive());
            turret.aim(follower.pose(), follower.velocity().omega,
                    FieldConstants.openingX(targetCell), FieldConstants.openingY(targetCell));

            PoseStorage.pose = follower.pose();   // TeleOp continues from here

            telemetry.addData("Step", !scoring.isDoneShooting() ? "Shooting preloads"
                    : (follower.currentPath() != null ? "Driving + intaking" : "Done"));
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.addData("Shooter", "%.0f / %.0f tps  %s", scoring.getShooterVelocity(),
                    scoring.getShooterTarget(), scoring.isShooterReady() ? "READY" : "");
            if (preloadsSkipped) telemetry.addLine("PRELOADS SKIPPED: the turret isn't homed");
            if (path1Problem != null) telemetry.addLine("NOT DRIVING, UNSAFE: " + path1Problem);
            telemetry.addData("Shots fired", "%d of %d", scoring.getShotsFired(), PRELOADED);
            telemetry.addData("Pollen sensors", scoring.getSensorStatus());
            telemetry.addData("Transfer", scoring.getTransferState());
            telemetry.addData("Battery", "%.2f V", scoring.getBatteryVolts());
            telemetry.addData("Turret / on target", "%s / %s", turretMotor.status(), turretOnTarget());
            telemetry.update();
        }

        scoring.stopAll();
    }

    /** True when the turret knows its angle and points at the hive. */
    private boolean turretOnTarget() {
        return turretKnowsAngle() && Math.abs(turret.aimErrorDeg()) < AIM_TOLERANCE_DEG;
    }

    /** True when the turret is homed and hasn't lost its position since. */
    private boolean turretKnowsAngle() {
        return turretMotor.isHomed() && !turretMotor.zeroSuspect;
    }

    // Drives in a straight line from start to path1. linear(start, path1) means
    // the heading changes evenly from start's heading to path1's heading
    // over the whole path (the robot turns while it drives).
    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    // >>> ADD MORE PATHS HERE, the same way as path1(). Example:
    //
    // private final Pose pickup = poseFactory.of(20, 30, 90);
    //
    // public Path path2() {
    //     return Paths.line(path1, pickup).linear(path1, pickup);
    // }
}
