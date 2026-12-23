package org.firstinspires.ftc.teamcode.shooter;

/**
 * Voltage-compensated flywheel velocity controller.
 *
 * No FTC SDK imports, so it can be unit-tested / simulated on a laptop.
 *
 * Why this exists: a motor power of 0.7 means "70% of whatever the battery has
 * right now". At 13.5 V that is ~9.5 V; at 11.8 V late in a match it is ~8.3 V,
 * so the flywheel runs slower and recovers slower. This controller works in
 * VOLTS and divides by the measured battery voltage at the end, so the motor
 * sees the same voltage no matter how drained the battery is (until it runs out
 * of headroom - see {@link #isSaturated()}).
 *
 * Model (all velocities in encoder ticks per second):
 *   volts = kS*sign(target) + kV*target + kA*targetAccel   (feedforward)
 *         + kP*error + kI*integral(error)                    (feedback)
 *   power = volts / batteryVolts
 *
 * Get kS and kV from ShooterCharacterization (do not guess them).
 */
public class FlywheelController {

    // ---- Gains (volts per tick/s etc.) ----
    public double kS = 0.0;     // volts to overcome static friction
    public double kV = 0.0;     // volts per (tick/s) of steady-state speed
    public double kA = 0.0;     // volts per (tick/s^2) - usually leave 0 for a flywheel
    public double kP = 0.0;     // volts per (tick/s) of error
    public double kI = 0.0;     // volts per (tick/s * s) of accumulated error

    /**
     * If error (target - measured) exceeds this many ticks/s, apply full power
     * to recover faster after a shot. 0 disables. This is the main lever for
     * keeping shot-to-shot cadence when the battery is low.
     */
    public double recoveryBoostThreshold = 0.0;

    /** Never command reverse power on the flywheel (avoids harsh braking). */
    public boolean allowReverse = false;

    /** Max |integral| contribution in volts (anti-windup). */
    public double maxIntegralVolts = 1.5;

    /** Only integrate when |error| is below this (ticks/s). Prevents windup during spin-up. */
    public double integralZone = 150.0;

    // ---- Ready gating ----
    public double readyToleranceTps = 40.0;   // |error| must be under this...
    public double readyHoldSeconds = 0.08;    // ...continuously for this long

    // ---- State ----
    private double target = 0.0;
    private double lastTarget = 0.0;
    private double integral = 0.0;
    private double lastError = 0.0;
    private double lastVolts = 0.0;
    private double lastPower = 0.0;
    private boolean saturated = false;
    private double inToleranceTime = 0.0;

    public void setTarget(double ticksPerSecond) {
        if (ticksPerSecond != target) {
            inToleranceTime = 0.0;
        }
        target = ticksPerSecond;
    }

    public double getTarget() { return target; }

    /**
     * @param measuredTps current flywheel velocity (ticks/s)
     * @param batteryVolts current (filtered) battery voltage
     * @param dt seconds since last call
     * @return motor power in [-1, 1] (or [0, 1] if !allowReverse)
     */
    public double update(double measuredTps, double batteryVolts, double dt) {
        if (dt <= 0) dt = 1e-3;
        if (batteryVolts < 6.0) batteryVolts = 6.0; // bad reading guard

        if (target == 0.0) {
            reset();
            return 0.0;
        }

        double error = target - measuredTps;
        double targetAccel = (target - lastTarget) / dt;
        lastTarget = target;

        // Feedforward (volts)
        double ff = kS * Math.signum(target) + kV * target + kA * targetAccel;

        // Integral with zone + clamp + conditional integration (anti-windup)
        if (Math.abs(error) < integralZone && !saturated) {
            integral += error * dt;
        }
        double iVolts = kI * integral;
        if (iVolts > maxIntegralVolts) { iVolts = maxIntegralVolts; if (kI != 0) integral = iVolts / kI; }
        if (iVolts < -maxIntegralVolts) { iVolts = -maxIntegralVolts; if (kI != 0) integral = iVolts / kI; }

        double volts = ff + kP * error + iVolts;

        double power;
        if (recoveryBoostThreshold > 0 && error > recoveryBoostThreshold) {
            power = Math.signum(target);
        } else {
            power = volts / batteryVolts;
        }

        double minPower = allowReverse ? -1.0 : 0.0;
        saturated = power >= 1.0 || power <= -1.0;
        power = Math.max(minPower, Math.min(1.0, power));

        // Ready tracking
        if (Math.abs(error) < readyToleranceTps) inToleranceTime += dt;
        else inToleranceTime = 0.0;

        lastError = error;
        lastVolts = volts;
        lastPower = power;
        return power;
    }

    public void reset() {
        integral = 0.0;
        inToleranceTime = 0.0;
        saturated = false;
        lastError = 0.0;
        lastVolts = 0.0;
        lastPower = 0.0;
        lastTarget = target;
    }

    /** True when the wheel has been at speed long enough to shoot consistently. */
    public boolean isReady() {
        return target != 0.0 && inToleranceTime >= readyHoldSeconds;
    }

    /**
     * True if the controller wanted more than the battery can give. If this is
     * true at steady state, NO code can hold this target at this voltage -
     * lower the target or gear the shooter differently.
     */
    public boolean isSaturated() { return saturated; }

    /**
     * Volts needed to hold the target at steady state. Compare to battery
     * voltage to know how much headroom is left.
     */
    public double steadyStateVoltsRequired() {
        return kS * Math.signum(target) + kV * target;
    }

    public double getLastError() { return lastError; }
    public double getLastVolts() { return lastVolts; }
    public double getLastPower() { return lastPower; }
}
