package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Every place Auto drives to, for the RED alliance. Change spots and their times HERE.
 *
 * x and y are inches, heading is degrees (0 = facing blue, 90 = facing the far side, 180 = facing red).
 * A spot is only used when "confirmed" is true. Leave it false until the real position is drawn and checked.
 *
 * WAYPOINTS: points the robot drives THROUGH to get to a spot from the OTHER side of the hive (audience side or
 * far side). From the same side, it drives in a straight line. To copy a path from the Pedro Visualizer:
 *   1. Draw the drive to the spot from the shooting spot on the OTHER side, as straight lines joined end to end.
 *      Put each corner where the robot should pass.
 *   2. Write each corner's x and y as via(x, y), in driving order, after the spot's cycleSec:
 *        new Spot("flower 2", 20, 100, 180, true, false, 2.0, 12, via(25, 35), via(20, 70));
 *      The two ends of the drive are NOT waypoints.
 *   3. Don't copy "control points" from a curved line: the robot doesn't pass through those.
 *   4. Look at Auto's INIT screen: the spot must say "ready", not UNSAFE.
 * The robot rounds the corners into one smooth curve, so it won't match your lines exactly. The safety check
 * uses the real curve. Use as few waypoints as you can (1 to 3): many of them can make the curve swing wide.
 * Driving away to the other side, the robot uses the same waypoints in reverse.
 */
public final class AutoField {
    private AutoField() {}

    /** The starting spot. Heading 180 faces the red side wall, so the robot faces the garden. */
    public static final Pose START = pose(55.3601, 6.5306, 180);

    // cycleSec = drive there + pick up + drive back + shoot. Auto shows each cycle's real time on the
    // Driver Hub: use the SLOWEST one you see.
    // >>> All times are PLACEHOLDERS: measure on v2.
    //                                                   x       y        heading  armDown  confirmed  pickupSec  cycleSec

    /** The garden, at the end of the drive the notes call "path1". Don't change it until the wall problem is measured. */
    public static final Spot GARDEN = new Spot("garden",     8.212,  6.0208,  180,     false,   true,      1.5,       10);

    // >>> PLACEHOLDERS, not real positions: draw them in the Pedro Visualizer, then set confirmed to true.
    public static final Spot FLOWER_1 = new Spot("flower 1", 20,     40,      180,     true,    false,     2.0,       12);
    public static final Spot FLOWER_2 = new Spot("flower 2", 20,     100,     180,     true,    false,     2.0,       12);

    // Where the robot shoots: one spot for each cell. After the hive tips, the other cell is up, so Auto changes spots.
    // >>> PLACEHOLDERS, not real positions. No cycle runs until the spot for the cell that's up is confirmed.
    public static final Spot SHOOT_AUDIENCE = new Spot("audience shooting spot", 40, 20, 180, false, false, 0,         0);
    public static final Spot SHOOT_FAR = new Spot("far shooting spot", 40, 115, 180,   false,   false,     0,         0);

    // Parking: any part of the robot in the loading zone counts, so each spot reaches just a little past the tape.
    // Two spots, so your partner fits too: A is the half nearer the audience, B the far half.
    // Pick with D-pad left / right during INIT. If one is blocked, the robot tries the other.
    // You only choose y, the MIDDLE of the robot. parkPose() works out the rest.
    // >>> PLACEHOLDERS, from the manual's figures and the estimated robot size. Check them on a field.
    /** How far the robot's front edge goes past the loading zone's tape. */
    public static double PARK_INSIDE_IN = 2.0;
    //                                                   middle y             confirmed
    public static final Spot PARK_A = parkSpot("park A", 95.1,                false);
    public static final Spot PARK_B = parkSpot("park B", 114.1,               false);

    /** One place on the field, and what the robot does there. */
    public static class Spot {
        public final String name;
        public final Pose pose;
        public final boolean armDown;     // lower the flower arm here?
        public final boolean confirmed;   // is this the real position?
        public final double pickupSec;    // longest time to wait for pollen here
        public final double cycleSec;     // time for the whole cycle
        public final List<Pose> waypoints;   // from the other side of the hive, in order

        Spot(String name, double x, double y, double headingDeg, boolean armDown, boolean confirmed,
             double pickupSec, double cycleSec, Pose... waypoints) {
            this.name = name;
            this.pose = pose(x, y, headingDeg);
            this.armDown = armDown;
            this.confirmed = confirmed;
            this.pickupSec = pickupSec;
            this.cycleSec = cycleSec;
            this.waypoints = Arrays.asList(waypoints);
        }

        /** The same waypoints in reverse, for driving away to the other side. */
        public List<Pose> waypointsBack() {
            List<Pose> back = new ArrayList<>(waypoints);
            Collections.reverse(back);
            return back;
        }
    }

    private static Spot parkSpot(String name, double middleY, boolean confirmed, Pose... waypoints) {
        Pose p = parkPose(middleY);
        return new Spot(name, p.x(), p.y(), 180, false, confirmed, 0, 0, waypoints);
    }

    /**
     * Where Pedro's point (the odometry point) must be to park facing the red wall. Pedro's point may not be the
     * middle of the robot, so this uses the settings in PathSafety. Measure those again and parking stays right.
     */
    static Pose parkPose(double middleY) {
        double tapeX = FieldConstants.RED_LOADING_ZONE[2];
        double frontX = tapeX - PARK_INSIDE_IN;                     // facing red, "past the tape" is a smaller x
        double x = frontX + PathSafety.POINT_TO_FRONT_IN;
        double y = middleY + PathSafety.POINT_TO_LEFT_IN - PathSafety.ROBOT_WIDTH_IN / 2;   // facing red, left is a smaller y
        return pose(x, y, 180);
    }

    /** A point to drive through. It has no heading: the robot turns evenly from the start to the end of the drive. */
    private static Pose via(double x, double y) { return new Pose(x, y); }

    private static Pose pose(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }
}
