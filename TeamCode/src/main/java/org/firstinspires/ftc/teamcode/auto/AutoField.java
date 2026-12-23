package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;

/**
 * Every place Auto drives to, for the RED alliance. Change spots and their times HERE.
 *
 * x and y are inches, heading is degrees (0 = facing blue, 90 = facing the far side, 180 = facing red).
 * A spot is only used when "confirmed" is true. Leave it false until the real position is drawn and checked.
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

    /** Where the robot shoots after a pickup. No cycle runs until this one is confirmed. */
    public static final Spot SHOOTING_SPOT = new Spot("shooting spot", 50, 20, 180,    false,   false,     0,         0);

    /** One place on the field, and what the robot does there. */
    public static class Spot {
        public final String name;
        public final Pose pose;
        public final boolean armDown;     // lower the flower arm here?
        public final boolean confirmed;   // is this the real position?
        public final double pickupSec;    // longest time to wait for pollen here
        public final double cycleSec;     // time for the whole cycle

        Spot(String name, double x, double y, double headingDeg, boolean armDown, boolean confirmed,
             double pickupSec, double cycleSec) {
            this.name = name;
            this.pose = pose(x, y, headingDeg);
            this.armDown = armDown;
            this.confirmed = confirmed;
            this.pickupSec = pickupSec;
            this.cycleSec = cycleSec;
        }
    }

    private static Pose pose(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }
}
