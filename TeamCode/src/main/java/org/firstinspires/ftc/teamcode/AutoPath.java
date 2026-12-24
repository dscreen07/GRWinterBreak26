package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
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
import java.util.Collections;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.IntSupplier;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.auto.AutoField.Spot;
import org.firstinspires.ftc.teamcode.auto.AutoScoring;
import org.firstinspires.ftc.teamcode.auto.PathSafety;
import org.firstinspires.ftc.teamcode.auto.PollenSensors;
import org.firstinspires.ftc.teamcode.auto.TipGuard;
import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants;
import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants.Cell;
import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants.Hive;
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
 *   5. park on spot A or B. If the way is blocked, back off and try the other one.
 * A cycle is skipped if its spot isn't confirmed, its path is unsafe, the turret isn't homed, or there
 * isn't enough time left. Then the next one is tried.
 * Until a SHOOTING SPOT is confirmed there are no cycles: after the preloads, the robot drives to the garden
 * with the intake on. Until a park spot is confirmed, it doesn't park.
 * TIPPING: near a tip, the robot shoots one pollen at a time and checks the camera after each one. When the
 * hive tips, it drives to the shooting spot on the other side before it shoots again (auto/TipGuard.java).
 * BUMP STOP: if something pushes the robot too close to the hive or the midline while it drives, it stops
 * right away. Then it parks if there's a safe way from there. If not, it stays put.
 *
 * WHERE TO CHANGE THINGS:
 *   the order               autoRoutine(), just below the settings
 *   spots, waypoints, times auto/AutoField.java (RED only: blue is worked out from red)
 *   parking and bumps       "PARKING" below
 *   the time budget         "TIME BUDGET" below
 *   robot size, safe zones  auto/PathSafety.java
 *   pollen sensors          auto/PollenSensors.java
 *
 * BEFORE START (INIT): press X to switch alliance RED <-> BLUE. Nothing moves during INIT.
 *   Press Y if your partner does / doesn't shoot preloads first. Yes = be careful from the first shot.
 *   Press D-pad left / right to pick park side A / B.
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
 * WHAT CARRIES INTO TELEOP: the alliance, the robot's position, the turret's zero, which cells are up, and the
 * estimated weight in your cell.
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
    public static double CYCLE_SHOOT_LIMIT_SEC = 8.0;
    /** Longest wait for the camera to confirm the cell is still up. After this, stop shooting. */
    public static double CAMERA_WAIT_SEC = 3.0;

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
     * The cells that start UP, from the competition manual (Figure 10-2): red's is on the audience side, blue's on
     * the far side. (Red was RED_FAR until 2026-12-23.)
     */
    private static final Cell START_UP_RED = Cell.RED_AUD, START_UP_BLUE = Cell.BLUE_FAR;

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

    private final TipGuard tipGuard = new TipGuard();
    private final ElapsedTime cameraWait = new ElapsedTime();   // how long feeding has been waiting for the camera
    private boolean partnerShootsFirst = true;   // picked with Y during INIT. Yes is the careful choice.
    private Spot lastSpot = null;                // where the robot last arrived
    private Spot parkSpot = AutoField.PARK_A;   // picked with the D-pad during INIT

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
                conditional(() -> AutoField.SHOOT_1.confirmed || AutoField.SHOOT_2.confirmed,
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
                                driveTo(AutoField.GARDEN))),
                park(),
                instant(() -> step = "Done"));
    }

    // =====================================================================
    //  TIME BUDGET. The only place that decides if there's enough time.
    // =====================================================================
    /** How long Auto lasts. */
    public static double AUTO_SEC = 30.0;
    /** Time saved for parking at the end. >>> Placeholder: measure on v2. */
    public static double PARK_SEC = 5.0;
    /** Time to drive to the other side of the hive and shoot there. >>> Placeholder: measure on v2. */
    public static double MOVE_SIDES_SEC = 6.0;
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

    /** Before parking: if a step runs late, every wait ends now, so there's still time to park. */
    private boolean outOfTime() { return timeLeft() < PARK_SEC + MARGIN_SEC; }

    /** After a tip: is there time to drive to the other side, shoot there, and still park? */
    private boolean enoughTimeToMoveSides() {
        return timeLeft() > MOVE_SIDES_SEC + PARK_SEC + MARGIN_SEC;
    }

    private double timeLeft() { return AUTO_SEC - autoTimer.seconds(); }

    // =====================================================================
    //  THE STEPS
    // =====================================================================

    /** Shoot what's loaded, from the starting spot. The first wait is longer: the turret has to home. */
    private Command shootPreloads() {
        return shootAndFollowTip(PRELOADED, RUN_INTAKE_FOR_PRELOADS, TURRET_WAIT_LIMIT_SEC, PRELOAD_TIME_LIMIT_SEC);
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
                                        lazy(() -> driveTo(shootingSpot())),
                                        conditional(() -> isAt(shootingSpot()),
                                                sequential(
                                                        instant(() -> tipGuard.movedSides()),
                                                        shootAndFollowTip(PollenSensors.CAPACITY, true,
                                                                CYCLE_AIM_LIMIT_SEC, CYCLE_SHOOT_LIMIT_SEC)),
                                                // Not there. Did the hive tip on the way?
                                                moveSidesIfTipped(() -> PollenSensors.CAPACITY)),
                                        instant(() -> scoring.stopShooter())),
                                note(spot.name + ": nothing picked up")),
                        instant(() -> cycleTimes += String.format("%s %.1f s   ", spot.name, cycleTimer.seconds()))),
                // Not run: canRun() already noted why.
                nothing());
    }

    /** Drive to a spot with the intake on. Leave when the robot is full, or after the spot's pickupSec. */
    private Command pickupAt(Spot spot) {
        return sequential(
                instant(() -> scoring.startIntake()),
                driveTo(spot),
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

    /** Shoot. If the hive tips and there's pollen left, drive to the other side and shoot the rest there. */
    private Command shootAndFollowTip(int count, boolean runIntake, double aimLimitSec, double totalLimitSec) {
        return sequential(
                shootUntilEmpty(count, runIntake, aimLimitSec, totalLimitSec),
                moveSidesIfTipped(() -> count - scoring.getShotsFired()));
    }

    private Command moveSidesIfTipped(IntSupplier pollenLeft) {
        return conditional(() -> tipGuard.mustMove(),
                lazy(() -> {
                    // Sensor A can be clear while a pollen sits between it and the flywheel. So "A is clear" isn't
                    // enough to say the robot is empty: then go by the shot count.
                    boolean aSeesPollen = scoring.sensorsWorking() && scoring.mayHavePollen();
                    int left = aSeesPollen ? PollenSensors.CAPACITY : pollenLeft.getAsInt();
                    Spot other = shootingSpot();
                    if (left <= 0) return note("TIP! Nothing left to shoot");
                    if (!other.confirmed) return note("TIP! Keeping the rest: " + other.name + " isn't confirmed");
                    if (!enoughTimeToMoveSides()) return note(String.format("TIP! Keeping the rest: only %.1f s left", timeLeft()));
                    return sequential(
                            note("TIP! Moving to the " + other.name),
                            driveTo(other),
                            conditional(() -> isAt(shootingSpot()),
                                    sequential(
                                            instant(() -> tipGuard.movedSides()),
                                            shootUntilEmpty(left, true, CYCLE_AIM_LIMIT_SEC, CYCLE_SHOOT_LIMIT_SEC)),
                                    nothing()));
                }),
                nothing());
    }

    /** Where to shoot from right now: it depends on which cell is up. */
    private Spot shootingSpot() {
        Cell up = hives.upCell(Alliance.current.hive());
        boolean startingCell = up == START_UP_RED || up == START_UP_BLUE;
        return startingCell ? AutoField.SHOOT_1 : AutoField.SHOOT_2;
    }

    /** Runs every loop: counts the pollen fired, looks for a tip, and decides if the transfer may feed. */
    private void watchHive() {
        double now = autoTimer.seconds();
        for (; pollenCounted < scoring.getPollenFired(); pollenCounted++) tipGuard.pollenFired(now);
        Hive hive = Alliance.current.hive();
        tipGuard.update(hives.upCell(hive));

        // The picture itself can be a little old, so add that to the reading's age.
        long ageMs = hives.confirmedAgoMs(hive, System.currentTimeMillis()) + VisionRelocalizer.MAX_STALENESS_MS;
        boolean mayFeed = tipGuard.mayFeed(now, ageMs / 1000.0, hives.everSeen(hive));
        scoring.setFeeding(mayFeed, tipGuard.oneAtATime(now));
        if (mayFeed || scoring.isDoneShooting()) cameraWait.reset();
    }

    private int pollenCounted = 0;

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
                                    cameraWait.reset();
                                    scoring.shootUntilEmpty(count, runIntake);
                                }),
                                waitUntil(() -> scoring.isDoneShooting()
                                        || tipGuard.mustMove() || cameraWait.seconds() > CAMERA_WAIT_SEC
                                        || stepTimer.seconds() > totalLimitSec || outOfTime()),
                                instant(() -> {
                                    if (cameraWait.seconds() > CAMERA_WAIT_SEC && !tipGuard.mustMove()) {
                                        notes += "stopped shooting: the camera can't confirm which cell is up\n";
                                    }
                                })),
                        // Not homed: the turret could be pointing anywhere, so don't shoot.
                        note("shooting skipped: the turret isn't homed")),
                instant(() -> scoring.stopShooter()));
    }

    /**
     * Drive to a spot from where the robot is NOW. If it's on the other side of the hive, go through the waypoints.
     */
    private Command driveTo(Spot spot) {
        return lazy(() -> driveTo(spot, waypointsFor(follower.pose(), lastSpot, spot)));
    }

    /**
     * Drive from where the robot is NOW, through the waypoints (if there are any), turning evenly on the way.
     * The path is checked first. If it's unsafe, the robot stays where it is.
     */
    private Command driveTo(Spot spot, List<Pose> waypoints) {
        return lazy(() -> {
            Path path = pathTo(follower.pose(), waypoints, spot);
            return sequential(
                    drive("to " + spot.name, path, () -> outOfTime()),
                    instant(() -> { if (isAt(spot)) lastSpot = spot; }));
        });
    }

    /** Check a path, then drive it. Stops early if stopEarly becomes true, or after DRIVE_TIME_LIMIT_SEC. */
    private Command drive(String name, Path path, BooleanSupplier stopEarly) {
        String problem = PathSafety.checkFromHere(name, path, Alliance.current, false);
        if (problem != null) return note("NOT DRIVING, UNSAFE: " + problem);

        step = "Driving " + name;
        stepTimer.reset();
        driving = true;   // the bump stop watches while this is true
        // race() ends when the drive finishes or has to stop. If it has to stop, follower.stop() is needed:
        // without it, Pedro would keep driving.
        return sequential(
                race(
                        follow(follower, path),
                        sequential(
                                waitUntil(() -> stepTimer.seconds() > DRIVE_TIME_LIMIT_SEC || stopEarly.getAsBoolean()),
                                instant(() -> follower.stop()))),
                instant(() -> driving = false));
    }

    // =====================================================================
    //  PARKING, and what to do when something is in the way
    // =====================================================================
    /** Blocked = slower than this (inches per second) for BLOCKED_SEC, and still BLOCKED_FAR_IN from the end. */
    public static double BLOCKED_SPEED = 2.0;   // >>> all placeholders: measure on v2
    public static double BLOCKED_SEC = 0.7;
    public static double BLOCKED_FAR_IN = 8.0;
    /** How far to back off before driving around, and the longest time for that. */
    public static double BACK_OFF_IN = 8.0;
    public static double BACK_OFF_LIMIT_SEC = 1.5;
    /** Only try the other side if there's at least this much time left. */
    public static double DETOUR_SEC = 4.0;
    /** While driving, stop if the robot gets this close to the hive zone or the midline. Keep it below PATH_MARGIN_IN. */
    public static double BUMP_STOP_IN = 1.0;

    private boolean driving = false;
    private boolean blocked = false;
    private final ElapsedTime sinceMoving = new ElapsedTime();
    private final List<Pose> trail = new ArrayList<>();   // where the robot has been during this park drive
    private int bumpStops = 0;
    private double bumpStopIn = BUMP_STOP_IN;             // smaller for a moment while leaving after a bump

    /** Park on the side picked in INIT. If the way is blocked, back off and try the other side once. */
    private Command park() {
        Spot other = parkSpot == AutoField.PARK_A ? AutoField.PARK_B : AutoField.PARK_A;
        return sequential(
                instant(() -> scoring.stopAll()),
                raiseArm(),
                conditional(() -> isParked(), nothing(), parkAt(parkSpot)),
                conditional(() -> blocked,
                        lazy(() -> detourTo(other)),
                        nothing()));
    }

    private Command parkAt(Spot spot) {
        return lazy(() -> {
            blocked = false;
            if (!spot.confirmed) return note(spot.name + ": not confirmed, so not parking there");
            sinceMoving.reset();
            trail.clear();
            return drive("to " + spot.name, pathTo(follower.pose(), waypointsFor(follower.pose(), lastSpot, spot), spot),
                    () -> isBlocked(spot));
        });
    }

    /** Back off the way the robot came, then park on the other side. If any of it is unsafe, stay put. */
    private Command detourTo(Spot other) {
        if (!other.confirmed) return note("blocked: staying put, " + other.name + " isn't confirmed");
        if (timeLeft() < DETOUR_SEC) return note(String.format("blocked: staying put, only %.1f s left", timeLeft()));

        // Check the WHOLE detour before moving at all.
        Pose here = follower.pose(), back = backOffPose();
        boolean needsBackOff = here.distance(back) > 1;
        Path backOff = Paths.line(here, back).linear(here, back);
        String problem = needsBackOff ? PathSafety.checkFromHere("backing off", backOff, Alliance.current, false) : null;
        if (problem == null) {
            problem = PathSafety.checkFromHere("detour to " + other.name,
                    pathTo(back, waypointsFor(back, lastSpot, other), other), Alliance.current, false);
        }
        if (problem != null) return note("blocked: staying put, UNSAFE: " + problem);

        return sequential(
                note("blocked: trying " + other.name),
                needsBackOff ? drive("back", backOff, () -> stepTimer.seconds() > BACK_OFF_LIMIT_SEC) : nothing(),
                parkAt(other));   // if this one is blocked too, the robot stops there
    }

    /** Any part of the robot in the loading zone counts as parked. */
    private boolean isParked() { return PathSafety.isInLoadingZone(follower.pose(), Alliance.current, 0); }

    private boolean isBlocked(Spot spot) {
        boolean near = follower.pose().distance(spot.pose()) < BLOCKED_FAR_IN;
        if (near || speed() > BLOCKED_SPEED) sinceMoving.reset();
        boolean stuck = sinceMoving.seconds() > BLOCKED_SEC;
        blocked = stuck && !isParked();   // already in the zone? Then stop here: that counts, no detour needed
        return stuck;
    }

    /** A place the robot just drove through, about BACK_OFF_IN behind it. It was clear a moment ago. */
    private Pose backOffPose() {
        Pose here = follower.pose();
        for (int i = trail.size() - 1; i >= 0; i--) {
            if (here.distance(trail.get(i)) >= BACK_OFF_IN) return trail.get(i);
        }
        return trail.isEmpty() ? here : trail.get(0);
    }

    private double speed() {
        Velocity v = follower.velocity();
        return Math.hypot(v.vx, v.vy);
    }

    /** Runs every loop: remembers where the robot has been, and stops it if a bump pushes it too close. */
    private void watchDrive() {
        if (!driving) return;
        Pose here = follower.pose();
        if (trail.isEmpty() || here.distance(trail.get(trail.size() - 1)) > 1) trail.add(here);

        boolean tooClose = PathSafety.clearance(here, Alliance.current, false) < bumpStopIn;
        if (tooClose) stopAfterBump();
        else if (PathSafety.clearance(here, Alliance.current, false) >= BUMP_STOP_IN) bumpStopIn = BUMP_STOP_IN;
    }

    private void stopAfterBump() {
        follower.stop();
        Scheduler.reset();   // forget the rest of the plan
        scoring.stopAll();
        driving = false;
        bumpStops++;
        step = "Stopped: too close to the hive or midline";
        if (bumpStops > 1) {
            notes += "BUMP STOP again: staying put\n";
            return;
        }
        notes += "BUMP STOP: parking if it's safe from here\n";
        stepTimer.reset();
        schedule(sequential(
                // Let the robot stop first, so the path starts where it really is.
                waitUntil(() -> speed() < BLOCKED_SPEED || stepTimer.seconds() > 0.5),
                instant(() -> bumpStopIn = Math.max(0.1,
                        Math.min(BUMP_STOP_IN, PathSafety.clearance(follower.pose(), Alliance.current, false) - 0.5))),
                park(),   // checks the path from here. If it's unsafe, the robot stays put.
                instant(() -> step = "Done")));
    }

    private Command nothing() { return instant(() -> { }); }

    private Command note(String message) { return instant(() -> notes += message + "\n"); }

    // =====================================================================
    //  THE CHECKS
    // =====================================================================

    /** Should this cycle run? If not, note the reason for the Driver Hub. */
    private boolean canRun(Spot spot) {
        Spot shooting = shootingSpot();
        String problem = problemWith(spot, follower.pose(), lastSpot, shooting);
        String reason = null;
        if (!spot.confirmed) reason = "not confirmed";
        else if (problem != null) reason = "UNSAFE, " + problem;
        else if (!shooting.confirmed) reason = shooting.name + " isn't confirmed";
        else if (!turretKnowsAngle()) reason = "the turret isn't homed";
        else if (!enoughTimeFor(spot)) reason = String.format("only %.1f s left", timeLeft());
        if (reason != null) notes += spot.name + " skipped: " + reason + "\n";
        return reason == null;
    }

    /**
     * Checks every drive a spot needs: there from "from", and to and from each shooting spot in the list.
     * Returns null if they're all safe. Only math: nothing moves.
     */
    private String problemWith(Spot spot, Pose from, Spot fromSpot, Spot... shootingSpots) {
        String problem = PathSafety.check("to " + spot.name,
                pathTo(from, waypointsFor(from, fromSpot, spot), spot), Alliance.current, false);
        if (problem == null && spot.armDown) {
            problem = PathSafety.problemAt(spot.pose(), Alliance.current, true, PathSafety.PATH_MARGIN_IN);
            if (problem != null) problem = spot.name + " with the arm down, " + problem;
        }
        for (Spot shooting : shootingSpots) {
            if (problem == null && shooting.confirmed) problem = checkBetween(spot, shooting);
            if (problem == null && shooting.confirmed) problem = checkBetween(shooting, spot);
        }
        return problem;
    }

    private static String checkBetween(Spot from, Spot to) {
        return PathSafety.check(from.name + " to " + to.name,
                pathTo(from.pose(), waypointsFor(from.pose(), from, to), to), Alliance.current, false);
    }

    /**
     * Waypoints are only for getting to the OTHER side of the hive. Use the ones for the spot you're driving to.
     * If it has none, use the ones for the spot you're leaving, in reverse. fromSpot can be null.
     */
    private static List<Pose> waypointsFor(Pose from, Spot fromSpot, Spot to) {
        boolean otherSide = (from.y() < FieldConstants.OFFSET_Y) != (to.pose().y() < FieldConstants.OFFSET_Y);
        if (!otherSide) return Collections.emptyList();
        if (!to.waypoints().isEmpty() || fromSpot == null) return to.waypoints();
        return fromSpot.waypointsBack();
    }

    /** A smooth path through every waypoint, or a straight line if there are none. The robot turns evenly. */
    private static Path pathTo(Pose from, List<Pose> waypoints, Spot spot) {
        List<Pose> points = new ArrayList<>(waypoints);
        points.add(0, from);
        points.add(spot.pose());
        return Paths.through(points.toArray(new Pose[0])).linear(from, spot.pose());
    }

    private boolean isAt(Spot spot) {
        Pose p = follower.pose();
        double turn = Math.toDegrees(Math.IEEEremainder(p.heading() - spot.pose().heading(), 2 * Math.PI));
        return p.distance(spot.pose()) < ARRIVED_IN && Math.abs(turn) < ARRIVED_DEG;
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
        follower.setPose(AutoField.start());   // no follower.update() here: nothing may move during INIT

        // Shooter, intake and transfer. Created here, but nothing moves until Start.
        scoring = new AutoScoring(hardwareMap);
        // Flower arm: found here, but it does NOT move during INIT.
        flower = new FlowerArm(hardwareMap);

        // Turret: placed by hand just before the homing switch, so it always homes fresh after START.
        MotorTurretActuator.forgetHome();
        turretMotor = new MotorTurretActuator(hardwareMap, "turret", "turretHome");
        turret = new Turret(turretMotor);

        // HIVE state + Limelight. Starting the camera doesn't move anything.
        hives = new HiveTracker(START_UP_RED, START_UP_BLUE);
        vision = new VisionRelocalizer(hardwareMap.get(Limelight3A.class, "limelight"), hives);
        vision.start(0);
        // The camera isn't measured on v2 yet, so don't let it move the robot's position.
        // It still reads the hive tags, so the turret knows which CELL is up.
        vision.applyCorrections = false;

        String spotReport = checkSpots();   // only math: nothing moves

        // ---- Waiting for Start: pick the alliance with X (only buttons are read here) ----
        boolean lastXInit = false, lastYInit = false;
        while (opModeInInit()) {
            scoring.readSensorsInInit();
            if (gamepad1.x && !lastXInit) {
                Alliance.current = Alliance.current.other();
                // Every spot just changed sides: start from the new place, and check the new paths.
                follower.setPose(AutoField.start());   // only sets numbers: nothing moves
                spotReport = checkSpots();
            }
            lastXInit = gamepad1.x;
            if (gamepad1.y && !lastYInit) partnerShootsFirst = !partnerShootsFirst;
            lastYInit = gamepad1.y;
            if (gamepad1.dpad_left) parkSpot = AutoField.PARK_A;
            if (gamepad1.dpad_right) parkSpot = AutoField.PARK_B;
            telemetry.addData("Alliance", "%s   (press X to change)", Alliance.current);
            telemetry.addData("Partner shoots preloads first", "%s   (press Y to change)", partnerShootsFirst ? "YES" : "NO");
            telemetry.addData("Parking", "%s   (D-pad left = A, nearer the middle; right = B, nearer the corner)", parkSpot.name);
            telemetry.addData("Place the robot", Alliance.current == Alliance.RED
                    ? "on the AUDIENCE wall, facing the RED wall" : "on the FAR wall, facing the BLUE wall");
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
        tipGuard.start(hives.upCell(Alliance.current.hive()), partnerShootsFirst);
        schedule(autoRoutine());

        while (opModeIsActive()) {
            // Scoring FIRST: it refreshes the sensor readings for this loop.
            scoring.update();
            follower.update();
            vision.update(follower, System.currentTimeMillis());   // only reads which CELL is up (no position corrections)
            watchHive();    // may the transfer feed, or could the hive be tipping?
            watchDrive();   // stops the robot if a bump pushed it too close to the hive or midline
            Scheduler.execute();
            flower.update();   // keeps the flower arm where the routine wants it

            // Turret: aim at your alliance's UP cell every loop (it homes first)
            Cell targetCell = hives.upCell(Alliance.current.hive());
            turret.aim(follower.pose(), follower.velocity().omega,
                    FieldConstants.openingX(targetCell), FieldConstants.openingY(targetCell));

            // TeleOp continues from here
            PoseStorage.pose = follower.pose();
            PoseStorage.redUp = hives.upCell(Hive.RED);
            PoseStorage.blueUp = hives.upCell(Hive.BLUE);
            PoseStorage.cellGrams = tipGuard.getGrams();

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
            telemetry.addData("Parked", isParked() ? "YES" : "no");
            telemetry.addData("Hive", tipGuard.status(autoTimer.seconds()));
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
            String problem = problemWith(spot, AutoField.start(), null, AutoField.SHOOT_1, AutoField.SHOOT_2);
            report.append("  ").append(spot.name).append(": ")
                    .append(!spot.confirmed ? "not confirmed" : problem == null ? "ready" : "UNSAFE: " + problem)
                    .append("\n");
            String wall = PathSafety.wallWarning("to " + spot.name,
                    pathTo(AutoField.start(), waypointsFor(AutoField.start(), null, spot), spot), spot.armDown);
            if (spot.confirmed && wall != null) report.append("  WALL WARNING: ").append(wall).append("\n");
        }
        // Parking usually starts from the shooting spot (or from the garden, until that's confirmed).
        Spot last = AutoField.SHOOT_2.confirmed ? AutoField.SHOOT_2
                : AutoField.SHOOT_1.confirmed ? AutoField.SHOOT_1 : AutoField.GARDEN;
        for (Spot spot : new Spot[]{AutoField.PARK_A, AutoField.PARK_B}) {
            Path path = pathTo(last.pose(), waypointsFor(last.pose(), last, spot), spot);
            String problem = PathSafety.check(last.name + " to " + spot.name, path, Alliance.current, false);
            // (0.1 in less, so rounding can't fail it)
            if (problem == null
                    && !PathSafety.isInLoadingZone(spot.pose(), Alliance.current, AutoField.PARK_INSIDE_IN - 0.1)) {
                problem = "doesn't reach the loading zone";
            }
            String wall = PathSafety.wallWarning("to " + spot.name, path, false);
            report.append("  ").append(spot.name).append(": ")
                    .append(!spot.confirmed ? "not confirmed" : problem == null ? "ready" : "UNSAFE: " + problem)
                    .append("\n");
            if (spot.confirmed && wall != null) report.append("  WALL WARNING: ").append(wall).append("\n");
        }
        // After a tip, the robot drives from one shooting spot to the other.
        Spot first = AutoField.SHOOT_1, second = AutoField.SHOOT_2;
        report.append("  shooting spots: 1 ").append(first.confirmed ? "ready" : "not confirmed")
                .append(", 2 ").append(second.confirmed ? "ready" : "not confirmed").append("\n");
        if (second.confirmed) {
            String problem = PathSafety.check("start to " + second.name,
                    pathTo(AutoField.start(), waypointsFor(AutoField.start(), null, second), second), Alliance.current, false);
            if (problem == null && first.confirmed) problem = checkBetween(first, second);
            if (problem == null && first.confirmed) problem = checkBetween(second, first);
            if (problem != null) report.append("  CHANGING SIDES IS UNSAFE: ").append(problem).append("\n");
        }
        if (!first.confirmed && !second.confirmed) {
            report.append("  so NO CYCLES (preloads, then drive to the garden)\n");
        }
        return report.toString();
    }
}
