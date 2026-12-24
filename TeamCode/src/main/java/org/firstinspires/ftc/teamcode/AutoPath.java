package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;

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

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.auto.AutoField.Spot;
import org.firstinspires.ftc.teamcode.auto.AutoScoring;
import org.firstinspires.ftc.teamcode.auto.PathSafety;
import org.firstinspires.ftc.teamcode.auto.PollenSensors;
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
 * ORDER (see autoRoutine()):
 *   1. shoot the preloads from the starting spot
 *   2. cycle: garden      (drive there, pick up pollen, drive back, shoot)
 *   3. cycle: flower 1    (same, with the flower arm down)
 *   4. cycle: flower 2
 *   5. stop everything
 * A cycle is skipped if its spot isn't confirmed, its path is unsafe, the turret isn't homed, or there
 * isn't enough time left. Then the next one is tried. Until the SHOOTING SPOT is confirmed there are no cycles: after the preloads,
 * the robot drives to the garden with the intake on and stops there.
 *
 * WHERE TO CHANGE THINGS:
 *   the order               autoRoutine(), just below the settings
 *   spots, waypoints, times auto/AutoField.java
 *   the time budget         "TIME BUDGET" below
 *   robot size, safe zones  auto/PathSafety.java
 *   pollen sensors          auto/PollenSensors.java
 *
 * BEFORE START (INIT): press X to switch alliance RED <-> BLUE. Nothing moves during INIT.
 *   Place the turret just before the homing switch (the INIT screen says which way it turns).
 *   The screen also shows which spots are ready, not confirmed, or UNSAFE.
 *
 * HOW THE STEPS WORK: each method that returns a Command is one step. sequential(A, B) runs A, then B.
 *   instant(() -> ...)          RUNS a line of code once, then moves on
 *   waitUntil(() -> ...)        WAITS until something is true
 *   conditional(question, A, B) runs A if the answer is yes, B if it's no
 *   race(A, B)                  runs both, moves on when ONE finishes
 *   lazy(() -> ...)             makes the step at the last moment, so it can use where the robot is NOW
 * Ivy docs: https://pedropathing.com/docs/ivy/utilities-and-decorators
 * Nothing here ever sleeps: the loop at the bottom runs the shooter, the driving and the turret together.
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

    // ======================= CYCLE SETTINGS =======================
    /**
     * Safety limit: if one drive takes longer than this many seconds (for example, the robot is blocked),
     * stop and go to the next step. Keep it longer than a normal drive. (Was PATH1_TIME_LIMIT_SEC.)
     */
    public static double DRIVE_TIME_LIMIT_SEC = 8.0;
    /** The robot has arrived when it's this close to a spot. If it isn't, it doesn't pick up or shoot there. */
    public static double ARRIVED_IN = 4.0;
    public static double ARRIVED_DEG = 15.0;
    /** Time for the flower arm to go up before driving away. >>> Placeholder: measure on v2. */
    public static double ARM_UP_SEC = 0.5;
    /** After a pickup: longest wait for the turret to aim, and longest time for aiming + shooting together. */
    public static double CYCLE_AIM_LIMIT_SEC = 1.5;
    public static double CYCLE_SHOOT_LIMIT_SEC = 6.0;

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
     * The spots in AutoField are for ONE alliance. They are NOT converted for the other yet.
     * INIT shows a warning if you pick the other alliance.
     */
    public static Alliance PATH_ALLIANCE = Alliance.RED;

    private Follower follower;
    private AutoScoring scoring;
    private FlowerArm flower;   // flower mechanism (two servos)
    private Turret turret;
    private MotorTurretActuator turretMotor;
    private HiveTracker hives;
    private VisionRelocalizer vision;

    private final ElapsedTime autoTimer = new ElapsedTime();    // since START
    private final ElapsedTime stepTimer = new ElapsedTime();    // since the current step began
    private final ElapsedTime cycleTimer = new ElapsedTime();   // since the current cycle began

    // For the Driver Hub
    private String step = "";
    private String cycleTimes = "";
    private String notes = "";   // what was skipped, and why

    // =====================================================================
    //  THE ORDER. Steps run one after another, top to bottom.
    // =====================================================================
    public Command autoRoutine() {
        return sequential(
                shootPreloads(),
                conditional(() -> AutoField.SHOOTING_SPOT.confirmed,
                        sequential(
                                // >>> Change the order, or add a cycle, here.
                                // Each cycle checks the time itself. If one doesn't fit, it's skipped and the
                                // next one is tried, so a shorter cycle can still run. A skipped cycle isn't
                                // tried again: there's only less time later.
                                cycle(AutoField.GARDEN),
                                cycle(AutoField.FLOWER_1),
                                cycle(AutoField.FLOWER_2)),
                        // No shooting spot yet: just drive to the garden with the intake on.
                        sequential(
                                instant(() -> scoring.startIntake()),
                                driveTo(AutoField.GARDEN, AutoField.GARDEN.waypoints))),
                instant(() -> {
                    scoring.stopAll();
                    step = "Done";
                }));
    }

    // =====================================================================
    //  TIME BUDGET. The only place that decides if there's enough time.
    // =====================================================================
    /** How long Auto lasts. */
    public static double AUTO_SEC = 30.0;
    /** Time saved for parking at the end. >>> Placeholder: measure on v2. */
    public static double PARK_SEC = 5.0;
    /** Extra time, in case something is slower than usual. */
    public static double MARGIN_SEC = 2.0;

    /**
     * Before each cycle: is there time to do ALL of it, and still park?
     * Example: 18 s left, and the cycle takes 10 s. 10 + 5 (park) + 2 (margin) = 17, so go.
     * With 16 s left, skip it: a half-finished cycle scores nothing and could cost you the park.
     */
    private boolean enoughTimeFor(Spot spot) {
        return timeLeft() > spot.cycleSec + PARK_SEC + MARGIN_SEC;
    }

    /** During a cycle: if it runs late, every wait ends now, so there's still time to park. */
    private boolean outOfTime() { return timeLeft() < PARK_SEC + MARGIN_SEC; }

    private double timeLeft() { return AUTO_SEC - autoTimer.seconds(); }

    // =====================================================================
    //  THE STEPS
    // =====================================================================

    /** Shoot what's loaded, from the starting spot. The first wait is longer: the turret has to home. */
    private Command shootPreloads() {
        return shootUntilEmpty(PRELOADED, RUN_INTAKE_FOR_PRELOADS, TURRET_WAIT_LIMIT_SEC, PRELOAD_TIME_LIMIT_SEC);
    }

    /** One whole cycle: pick up at a spot, drive back, shoot. Skipped if it can't be done safely and in time. */
    private Command cycle(Spot spot) {
        return conditional(() -> canRun(spot),
                sequential(
                        instant(() -> cycleTimer.reset()),
                        pickupAt(spot),
                        // If the sensors see nothing to shoot, don't waste time driving back.
                        conditional(() -> scoring.mayHavePollen(),
                                sequential(
                                        instant(() -> scoring.spinUpFar()),   // early, so it's ready on arrival
                                        driveTo(AutoField.SHOOTING_SPOT, spot.waypointsBack()),
                                        conditional(() -> isAt(AutoField.SHOOTING_SPOT),
                                                shootUntilEmpty(PollenSensors.CAPACITY, true,
                                                        CYCLE_AIM_LIMIT_SEC, CYCLE_SHOOT_LIMIT_SEC),
                                                instant(() -> scoring.stopShooter()))),
                                note(spot.name + ": nothing picked up")),
                        instant(() -> cycleTimes += String.format("%s %.1f s   ", spot.name, cycleTimer.seconds()))),
                // Not run: canRun() already noted why.
                nothing());
    }

    /** Drive to a spot with the intake on. Leave when the robot is full, or after the spot's pickupSec. */
    private Command pickupAt(Spot spot) {
        return sequential(
                instant(() -> scoring.startIntake()),
                driveTo(spot, spot.waypoints),
                conditional(() -> isAt(spot) && !scoring.isFull(),
                        sequential(
                                instant(() -> {
                                    step = "Picking up at " + spot.name;
                                    if (spot.armDown) flower.deploy();
                                    stepTimer.reset();
                                }),
                                waitUntil(() -> scoring.isFull() || stepTimer.seconds() > spot.pickupSec || outOfTime()),
                                raiseArm()),
                        nothing()),
                instant(() -> scoring.stopIntake()));
    }

    /** Flower arm up, and wait for it, so the robot never drives with the arm down. */
    private Command raiseArm() {
        return conditional(() -> flower.isDeployed(),
                sequential(
                        instant(() -> {
                            flower.stow();
                            stepTimer.reset();
                        }),
                        waitUntil(() -> stepTimer.seconds() > ARM_UP_SEC)),
                nothing());
    }

    /**
     * Aim, then shoot until the robot is empty (AutoScoring.shootUntilEmpty() decides when that is).
     * aimLimitSec: longest wait for the turret. totalLimitSec: longest time for this whole step.
     */
    private Command shootUntilEmpty(int count, boolean runIntake, double aimLimitSec, double totalLimitSec) {
        return sequential(
                instant(() -> {
                    step = "Aiming";
                    scoring.spinUpFar();
                    stepTimer.reset();
                }),
                waitUntil(() -> turretOnTarget() || stepTimer.seconds() > aimLimitSec || outOfTime()),
                conditional(() -> turretKnowsAngle(),
                        sequential(
                                instant(() -> {
                                    step = "Shooting";
                                    scoring.shootUntilEmpty(count, runIntake);
                                }),
                                waitUntil(() -> scoring.isDoneShooting()
                                        || stepTimer.seconds() > totalLimitSec || outOfTime())),
                        // Not homed: the turret could be pointing anywhere, so don't shoot.
                        note("shooting skipped: the turret isn't homed")),
                instant(() -> scoring.stopShooter()));
    }

    /**
     * Drive from where the robot is NOW, through the waypoints (if there are any), turning evenly on the way.
     * The path is checked first. If it's unsafe, the robot stays where it is.
     */
    private Command driveTo(Spot spot, List<Pose> waypoints) {
        return lazy(() -> {
            Path path = pathTo(follower.pose(), waypoints, spot);
            String problem = PathSafety.check("to " + spot.name, path, PATH_ALLIANCE, false);
            if (problem != null) return note("NOT DRIVING, UNSAFE: " + problem);

            step = "Driving to " + spot.name;
            stepTimer.reset();
            // race() ends when the drive finishes or time runs out. If time runs out, follower.stop() is
            // needed: without it, Pedro would keep driving.
            return race(
                    follow(follower, path),
                    sequential(
                            waitUntil(() -> stepTimer.seconds() > DRIVE_TIME_LIMIT_SEC || outOfTime()),
                            instant(() -> follower.stop())));
        });
    }

    private Command nothing() { return instant(() -> { }); }

    private Command note(String message) { return instant(() -> notes += message + "\n"); }

    // =====================================================================
    //  THE CHECKS
    // =====================================================================

    /** Should this cycle run? If not, note the reason for the Driver Hub. */
    private boolean canRun(Spot spot) {
        String problem = problemWith(spot, follower.pose());
        String reason = null;
        if (!spot.confirmed) reason = "not confirmed";
        else if (problem != null) reason = "UNSAFE, " + problem;
        else if (!turretKnowsAngle()) reason = "the turret isn't homed";
        else if (!enoughTimeFor(spot)) reason = String.format("only %.1f s left", timeLeft());
        if (reason != null) notes += spot.name + " skipped: " + reason + "\n";
        return reason == null;
    }

    /**
     * Checks every drive a spot needs: there from "from", back to the shooting spot, and there again from the
     * shooting spot. Returns null if they're all safe. Only math: nothing moves.
     */
    private String problemWith(Spot spot, Pose from) {
        String problem = PathSafety.check("to " + spot.name, pathTo(from, spot.waypoints, spot), PATH_ALLIANCE, false);
        if (problem == null && spot.armDown) {
            problem = PathSafety.problemAt(spot.pose, PATH_ALLIANCE, true, PathSafety.PATH_MARGIN_IN);
            if (problem != null) problem = spot.name + " with the arm down, " + problem;
        }
        if (problem == null && AutoField.SHOOTING_SPOT.confirmed) {
            Spot shooting = AutoField.SHOOTING_SPOT;
            problem = PathSafety.check(spot.name + " to " + shooting.name, 
                    pathTo(spot.pose, spot.waypointsBack(), shooting), PATH_ALLIANCE, false);
            if (problem == null) {
                problem = PathSafety.check(shooting.name + " to " + spot.name, 
                        pathTo(shooting.pose, spot.waypoints, spot), PATH_ALLIANCE, false);
            }
        }
        return problem;
    }

    /** A smooth path through every waypoint, or a straight line if there are none. The robot turns evenly. */
    private static Path pathTo(Pose from, List<Pose> waypoints, Spot spot) {
        List<Pose> points = new ArrayList<>(waypoints);
        points.add(0, from);
        points.add(spot.pose);
        return Paths.through(points.toArray(new Pose[0])).linear(from, spot.pose);
    }

    private boolean isAt(Spot spot) {
        Pose p = follower.pose();
        double turn = Math.toDegrees(Math.IEEEremainder(p.heading() - spot.pose.heading(), 2 * Math.PI));
        return p.distance(spot.pose) < ARRIVED_IN && Math.abs(turn) < ARRIVED_DEG;
    }

    /** True when the turret knows its angle and points at the hive. */
    private boolean turretOnTarget() {
        return turretKnowsAngle() && Math.abs(turret.aimErrorDeg()) < AIM_TOLERANCE_DEG;
    }

    /** True when the turret is homed and hasn't lost its position since. */
    private boolean turretKnowsAngle() {
        return turretMotor.isHomed() && !turretMotor.zeroSuspect;
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(AutoField.START);   // no follower.update() here: nothing may move during INIT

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
        // The camera isn't measured on v2 yet, so don't let it move the robot's position.
        // It still reads the hive tags, so the turret knows which CELL is up.
        vision.applyCorrections = false;

        String spotReport = checkSpots();   // only math: nothing moves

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
            telemetry.addLine(spotReport);
            telemetry.update();
        }
        if (isStopRequested()) return;

        // First thing after Start: stow the flower arm (up), so it's out of the way.
        flower.stow();
        flower.update();

        scoring.checkPreloads(PRELOADED);   // can the pollen sensors see the preloads? If not, use timing
        autoTimer.reset();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            // Scoring FIRST: it refreshes the sensor readings for this loop.
            scoring.update();
            follower.update();
            vision.update(follower, System.currentTimeMillis());   // only reads which CELL is up (no position corrections)
            Scheduler.execute();
            flower.update();   // keeps the flower arm where the routine wants it

            // Turret: aim at your alliance's UP cell every loop (it homes first)
            Cell targetCell = hives.upCell(Alliance.current.hive());
            turret.aim(follower.pose(), follower.velocity().omega,
                    FieldConstants.openingX(targetCell), FieldConstants.openingY(targetCell));

            PoseStorage.pose = follower.pose();   // TeleOp continues from here

            telemetry.addData("Step", "%s   (%.1f s left)", step, Math.max(0, timeLeft()));
            if (!cycleTimes.isEmpty()) telemetry.addData("Cycle times", cycleTimes);
            if (!notes.isEmpty()) telemetry.addLine(notes);
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.addData("Shooter", "%.0f / %.0f tps  %s", scoring.getShooterVelocity(),
                    scoring.getShooterTarget(), scoring.isShooterReady() ? "READY" : "");
            telemetry.addData("Shots fired", scoring.getShotsFired());
            telemetry.addData("Pollen sensors", scoring.getSensorStatus());
            telemetry.addData("Transfer", scoring.getTransferState());
            telemetry.addData("Battery", "%.2f V", scoring.getBatteryVolts());
            telemetry.addData("Turret / on target", "%s / %s", turretMotor.status(), turretOnTarget());
            telemetry.update();
        }

        scoring.stopAll();
    }

    /** For INIT: is each spot ready, not confirmed, or unsafe? Also warns about paths that go past a wall. */
    private String checkSpots() {
        StringBuilder report = new StringBuilder("SPOTS\n");
        for (Spot spot : new Spot[]{AutoField.GARDEN, AutoField.FLOWER_1, AutoField.FLOWER_2}) {
            String problem = problemWith(spot, AutoField.START);
            report.append("  ").append(spot.name).append(": ")
                    .append(!spot.confirmed ? "not confirmed" : problem == null ? "ready" : "UNSAFE: " + problem)
                    .append("\n");
            String wall = PathSafety.wallWarning("to " + spot.name,
                    pathTo(AutoField.START, spot.waypoints, spot), spot.armDown);
            if (spot.confirmed && wall != null) report.append("  WALL WARNING: ").append(wall).append("\n");
        }
        if (!AutoField.SHOOTING_SPOT.confirmed) {
            report.append("  shooting spot: not confirmed, so NO CYCLES (preloads, then drive to the garden)\n");
        }
        return report.toString();
    }
}
