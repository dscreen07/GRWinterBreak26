package org.firstinspires.ftc.teamcode.flower;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Flower mechanism: two servos that swing down to take pollen out of the flower.
 *
 * STOWED = up, DEPLOYED = down.
 * The RIGHT servo (robot's right) is reversed, so both servos get the SAME position
 * numbers below and still turn the mechanism the same way (checked on the robot).
 *
 * Nothing moves when this is created (INIT). The servos only move on the
 * first update() call, which happens after START.
 */
public class FlowerArm {
    // ---- Driver Hub configuration names (type: Servo) ----
    public static final String LEFT_SERVO = "flowerLeft";
    public static final String RIGHT_SERVO = "flowerRight";

    // ---- Positions ----
    public static double STOWED = 0.37;     // up
    public static double DEPLOYED = 0.64;   // down

    /**
     * Small correction for the LEFT servo only, if the two sides don't line up
     * (one side up or down a little more than the other). Try steps of 0.01.
     * Leave at 0 if both sides match.
     */
    public static double LEFT_TRIM = 0.0;

    private final Servo left, right;
    private boolean deployed = false;

    public FlowerArm(HardwareMap hardwareMap) {
        left = hardwareMap.get(Servo.class, LEFT_SERVO);
        right = hardwareMap.get(Servo.class, RIGHT_SERVO);
        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(Servo.Direction.REVERSE);  // robot's right servo is mirrored
        // No setPosition() here: nothing may move during INIT.
    }

    public void deploy() { deployed = true; }
    public void stow() { deployed = false; }
    public void toggle() { deployed = !deployed; }
    public boolean isDeployed() { return deployed; }

    /** Call every loop after START. Sends the current position to both servos. */
    public void update() {
        double pos = deployed ? DEPLOYED : STOWED;
        right.setPosition(pos);
        left.setPosition(Math.max(0, Math.min(1, pos + LEFT_TRIM)));
    }
}
