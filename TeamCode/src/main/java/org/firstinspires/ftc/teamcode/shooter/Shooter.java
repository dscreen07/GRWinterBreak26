package org.firstinspires.ftc.teamcode.shooter;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

/**
 * Shooter subsystem. Use this in TeleOp and Auto:
 *
 *   Shooter shooter = new Shooter(hardwareMap);
 *   ...loop:
 *   shooter.setTargetTps(ShooterConstants.TARGET_FAR);
 *   shooter.update();                       // EVERY loop
 *   if (shooter.isReady() && gamepad1.right_bumper) feeder.fire();
 *
 * IMPORTANT: this class turns on MANUAL bulk caching and clears the cache in
 * update(). If your other code also manages bulk caching, call
 * update(false) and clear the cache yourself once per loop.
 */
public class Shooter {
    private final DcMotorEx leader;
    private final DcMotorEx follower; // may be null
    private final List<LynxModule> hubs;
    private final BatteryMonitor battery;
    private final ElapsedTime loopTimer = new ElapsedTime();

    public final FlywheelController controller = new FlywheelController();

    private double measuredTps = 0.0;
    private double lastDt = 0.0;

    public Shooter(HardwareMap hardwareMap) {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        leader = hardwareMap.get(DcMotorEx.class, ShooterConstants.LEADER_MOTOR);
        follower = ShooterConstants.FOLLOWER_MOTOR == null ? null
                : hardwareMap.get(DcMotorEx.class, ShooterConstants.FOLLOWER_MOTOR);

        configure(leader, ShooterConstants.LEADER_REVERSED);
        if (follower != null) configure(follower, ShooterConstants.FOLLOWER_REVERSED);

        battery = new BatteryMonitor(hardwareMap);
        applyConstants();
        loopTimer.reset();
    }

    private static void configure(DcMotorEx m, boolean reversed) {
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        // We run our own velocity loop, so DON'T use RUN_USING_ENCODER (the hub's
        // built-in velocity PID is not voltage compensated). Encoder still counts.
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // FLOAT so the flywheel coasts down instead of slamming to a stop.
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    /** Re-read gains from ShooterConstants (call after changing them live). */
    public void applyConstants() {
        controller.kS = ShooterConstants.kS;
        controller.kV = ShooterConstants.kV;
        controller.kP = ShooterConstants.kP;
        controller.kI = ShooterConstants.kI;
        controller.recoveryBoostThreshold = ShooterConstants.RECOVERY_BOOST_TPS;
        controller.readyToleranceTps = ShooterConstants.READY_TOLERANCE_TPS;
        controller.readyHoldSeconds = ShooterConstants.READY_HOLD_SEC;
    }

    public void setTargetTps(double tps) { controller.setTarget(tps); }
    public void setTargetRpm(double rpm) { controller.setTarget(ShooterConstants.rpmToTps(rpm)); }
    public void stop() { controller.setTarget(0); }

    public void update() { update(true); }

    public void update(boolean clearBulkCache) {
        if (clearBulkCache) for (LynxModule hub : hubs) hub.clearBulkCache();

        lastDt = loopTimer.seconds();
        loopTimer.reset();

        double volts = battery.update();
        // Leader direction setting also applies to getVelocity(), so this is
        // positive when the wheel spins the "shooting" way.
        measuredTps = leader.getVelocity();

        double power = controller.update(measuredTps, volts, lastDt);
        leader.setPower(power);
        if (follower != null) follower.setPower(power);
    }

    /** Raw open-loop power, bypassing the controller (used for characterization). */
    public void setRawPower(double power) {
        controller.setTarget(0);
        leader.setPower(power);
        if (follower != null) follower.setPower(power);
    }

    /** Read sensors without running the controller (used for characterization). */
    public void readOnly() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        lastDt = loopTimer.seconds();
        loopTimer.reset();
        battery.update();
        measuredTps = leader.getVelocity();
    }

    public boolean isReady() { return controller.isReady(); }
    public double getVelocityTps() { return measuredTps; }
    public double getVelocityRpm() { return ShooterConstants.tpsToRpm(measuredTps); }
    public double getBatteryVolts() { return battery.getFiltered(); }
    public double getRawBatteryVolts() { return battery.getLastRaw(); }
    public double getLoopDt() { return lastDt; }

    /** Volts of headroom left at steady state. Negative = target unreachable. */
    public double getHeadroomVolts() {
        return battery.getFiltered() - controller.steadyStateVoltsRequired();
    }

    /** Fastest target you should use if you want it to hold at DESIGN_MIN_VOLTS. */
    public static double maxSafeTargetTps() {
        if (ShooterConstants.kV <= 0) return Double.NaN;
        double usable = ShooterConstants.DESIGN_MIN_VOLTS * ShooterConstants.HEADROOM_FRACTION;
        return (usable - ShooterConstants.kS) / ShooterConstants.kV;
    }
}
