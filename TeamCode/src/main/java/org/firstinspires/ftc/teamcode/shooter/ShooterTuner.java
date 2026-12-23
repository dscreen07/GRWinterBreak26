package org.firstinspires.ftc.teamcode.shooter;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * STEP 2 + STEP 3: live-tune kP / boost / targets, and log every shot so you
 * can compare a fresh battery against an end-of-match battery.
 *
 * Gamepad 1:
 *   A           spin up / stop
 *   dpad up/dn  target +/- 25 tps
 *   dpad l/r    choose which gain to edit
 *   RB / LB     selected gain x1.15 / /1.15  (or +/- 0.05 V for kS)
 *   Y           zero the selected gain
 *   X           reset shot statistics
 *   B           cycle target presets (NEAR / FAR)
 *
 * Feed scoring elements by hand or with the transfer.
 * Each shot is detected from the speed dip and written to
 *   /sdcard/FIRST/shooter_logs/shots_<date>.csv
 * Pull logs with: adb pull /sdcard/FIRST/shooter_logs
 */
@TeleOp(name = "Shooter 2: Tuner + Shot Logger", group = "Shooter Tuning")
@Disabled
public class ShooterTuner extends LinearOpMode {

    private static final String[] GAIN_NAMES = {"kP", "kI", "boostTps", "kV", "kS"};
    private int selected = 0;

    // Shot detection
    private static final double SHOT_DIP_TPS = 120;   // a drop bigger than this = a shot
    private boolean inShot = false;
    private double shotStartTime, shotMinTps, shotVoltsAtStart;
    private int shotCount = 0;
    private double sumRecovery = 0, sumDip = 0, worstRecovery = 0;
    private double lastRecovery = 0, lastDip = 0;

    private FileWriter log;

    @Override
    public void runOpMode() {
        Shooter shooter = new Shooter(hardwareMap);
        double target = ShooterConstants.TARGET_FAR;
        boolean spinning = false;
        boolean presetFar = true;

        openLog();

        Edge a = new Edge(), up = new Edge(), dn = new Edge(), l = new Edge(), r = new Edge(),
             rb = new Edge(), lb = new Edge(), y = new Edge(), x = new Edge(), b = new Edge();

        telemetry.addLine("Shooter tuner ready. A = spin.");
        if (ShooterConstants.kV == 0) telemetry.addLine("WARNING: kV = 0. Run 'Shooter 1' first.");
        telemetry.update();
        waitForStart();

        ElapsedTime clock = new ElapsedTime();
        double maxLoopMs = 0;

        while (opModeIsActive()) {
            // ---- input ----
            if (a.rose(gamepad1.a)) { spinning = !spinning; resetShotTracking(); }
            if (up.rose(gamepad1.dpad_up)) target += 25;
            if (dn.rose(gamepad1.dpad_down)) target = Math.max(0, target - 25);
            if (r.rose(gamepad1.dpad_right)) selected = (selected + 1) % GAIN_NAMES.length;
            if (l.rose(gamepad1.dpad_left)) selected = (selected + GAIN_NAMES.length - 1) % GAIN_NAMES.length;
            if (rb.rose(gamepad1.right_bumper)) adjust(true);
            if (lb.rose(gamepad1.left_bumper)) adjust(false);
            if (y.rose(gamepad1.y)) zeroSelected();
            if (x.rose(gamepad1.x)) { shotCount = 0; sumRecovery = sumDip = worstRecovery = 0; }
            if (b.rose(gamepad1.b)) {
                presetFar = !presetFar;
                target = presetFar ? ShooterConstants.TARGET_FAR : ShooterConstants.TARGET_NEAR;
            }

            shooter.applyConstants();
            shooter.setTargetTps(spinning ? target : 0);
            shooter.update();

            double now = clock.seconds();
            double vel = shooter.getVelocityTps();
            maxLoopMs = Math.max(maxLoopMs, shooter.getLoopDt() * 1000);

            // ---- shot detection ----
            if (target != lastTarget) { resetShotTracking(); lastTarget = target; }
            if (spinning) {
                if (!inShot) {
                    if (shooter.isReady()) {
                        armed = true;
                        lastReadyTime = now;   // dip starts right after the last "ready" loop
                    } else if (armed && (target - vel) > SHOT_DIP_TPS) {
                        inShot = true;
                        armed = false;
                        shotStartTime = lastReadyTime;
                        shotMinTps = vel;
                        shotVoltsAtStart = shooter.getBatteryVolts();
                    }
                }
                if (inShot) {
                    shotMinTps = Math.min(shotMinTps, vel);
                    if (shooter.isReady()) {
                        inShot = false;
                        lastRecovery = now - shotStartTime;
                        lastDip = target - shotMinTps;
                        shotCount++;
                        sumRecovery += lastRecovery;
                        sumDip += lastDip;
                        worstRecovery = Math.max(worstRecovery, lastRecovery);
                        writeShot(now, target, shotVoltsAtStart, shotMinTps, lastDip, lastRecovery);
                    }
                }
            }

            // ---- telemetry ----
            telemetry.addData("State", spinning ? (shooter.isReady() ? "READY" : "spinning up") : "stopped");
            telemetry.addData("Target", "%.0f tps (%.0f rpm) [%s]", target,
                    ShooterConstants.tpsToRpm(target), presetFar ? "FAR" : "NEAR");
            telemetry.addData("Velocity", "%.0f tps  err %.0f", vel, target - vel);
            telemetry.addData("Battery", "%.2f V (raw %.2f)", shooter.getBatteryVolts(), shooter.getRawBatteryVolts());
            telemetry.addData("Motor power", "%.3f %s", shooter.controller.getLastPower(),
                    shooter.controller.isSaturated() ? "SATURATED" : "");
            telemetry.addData("Headroom", "%.2f V", shooter.getHeadroomVolts());
            telemetry.addData("Max safe target", "%.0f tps @ %.1f V",
                    Shooter.maxSafeTargetTps(), ShooterConstants.DESIGN_MIN_VOLTS);
            if (spinning && !shooter.isReady() && !inShot
                    && Math.abs(target - vel) < 4 * ShooterConstants.READY_TOLERANCE_TPS
                    && Math.abs(target - vel) > ShooterConstants.READY_TOLERANCE_TPS) {
                telemetry.addLine("!! Stuck just outside READY: raise kP, add a little kI, or re-run Shooter 1");
            }
            if (spinning && target > Shooter.maxSafeTargetTps()) {
                telemetry.addLine("!! Target above max safe - will sag late in match");
            }
            telemetry.addLine();
            telemetry.addData("Editing", ">> %s = %s", GAIN_NAMES[selected], gainValue());
            telemetry.addData("kP / kI", "%.5f / %.5f", ShooterConstants.kP, ShooterConstants.kI);
            telemetry.addData("kS / kV", "%.4f / %.6f", ShooterConstants.kS, ShooterConstants.kV);
            telemetry.addData("Boost", "%.0f tps", ShooterConstants.RECOVERY_BOOST_TPS);
            telemetry.addLine();
            telemetry.addData("Shots", shotCount);
            telemetry.addData("Last dip / recovery", "%.0f tps / %.0f ms", lastDip, lastRecovery * 1000);
            if (shotCount > 0) {
                telemetry.addData("Avg dip / recovery", "%.0f tps / %.0f ms",
                        sumDip / shotCount, sumRecovery / shotCount * 1000);
                telemetry.addData("Worst recovery", "%.0f ms", worstRecovery * 1000);
            }
            telemetry.addData("Loop", "%.1f ms (max %.1f)", shooter.getLoopDt() * 1000, maxLoopMs);
            telemetry.addData("Log", log != null ? "writing" : "FAILED to open");
            telemetry.update();
        }

        shooter.stop();
        shooter.update();
        closeLog();
    }

    private boolean armed = false;
    private double lastReadyTime = 0;
    private double lastTarget = Double.NaN;

    private void resetShotTracking() { inShot = false; armed = false; }

    private void adjust(boolean upDir) {
        double f = upDir ? 1.15 : 1 / 1.15;
        switch (selected) {
            case 0: ShooterConstants.kP = ShooterConstants.kP == 0 && upDir ? 0.001 : ShooterConstants.kP * f; break;
            case 1: ShooterConstants.kI = ShooterConstants.kI == 0 && upDir ? 0.0005 : ShooterConstants.kI * f; break;
            case 2: ShooterConstants.RECOVERY_BOOST_TPS =
                    ShooterConstants.RECOVERY_BOOST_TPS == 0 && upDir ? 50 : ShooterConstants.RECOVERY_BOOST_TPS * f; break;
            case 3: ShooterConstants.kV *= f; break;
            case 4: ShooterConstants.kS += upDir ? 0.05 : -0.05; break;
        }
    }

    private void zeroSelected() {
        switch (selected) {
            case 0: ShooterConstants.kP = 0; break;
            case 1: ShooterConstants.kI = 0; break;
            case 2: ShooterConstants.RECOVERY_BOOST_TPS = 0; break;
            case 3: break; // never zero kV by accident
            case 4: ShooterConstants.kS = 0; break;
        }
    }

    private String gainValue() {
        switch (selected) {
            case 0: return String.format(Locale.US, "%.5f", ShooterConstants.kP);
            case 1: return String.format(Locale.US, "%.5f", ShooterConstants.kI);
            case 2: return String.format(Locale.US, "%.0f", ShooterConstants.RECOVERY_BOOST_TPS);
            case 3: return String.format(Locale.US, "%.6f", ShooterConstants.kV);
            default: return String.format(Locale.US, "%.4f", ShooterConstants.kS);
        }
    }

    // ---- CSV logging ----
    private void openLog() {
        try {
            File dir = new File("/sdcard/FIRST/shooter_logs");
            //noinspection ResultOfMethodCallIgnored
            dir.mkdirs();
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            log = new FileWriter(new File(dir, "shots_" + stamp + ".csv"));
            log.write("t_sec,target_tps,battery_v,min_tps,dip_tps,recovery_ms,kP,kV,kS,boost_tps\n");
        } catch (IOException e) {
            log = null;
        }
    }

    private void writeShot(double t, double target, double volts, double minTps, double dip, double rec) {
        if (log == null) return;
        try {
            log.write(String.format(Locale.US, "%.3f,%.0f,%.3f,%.0f,%.0f,%.0f,%.6f,%.6f,%.4f,%.0f\n",
                    t, target, volts, minTps, dip, rec * 1000, ShooterConstants.kP,
                    ShooterConstants.kV, ShooterConstants.kS, ShooterConstants.RECOVERY_BOOST_TPS));
            log.flush();
        } catch (IOException ignored) { }
    }

    private void closeLog() {
        if (log != null) try { log.close(); } catch (IOException ignored) { }
    }

    /** Rising-edge detector for buttons. */
    private static class Edge {
        private boolean last = false;
        boolean rose(boolean now) { boolean r = now && !last; last = now; return r; }
    }
}
