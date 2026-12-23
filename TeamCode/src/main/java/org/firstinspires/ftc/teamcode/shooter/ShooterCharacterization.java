package org.firstinspires.ftc.teamcode.shooter;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * STEP 1: measure kS and kV. Run with NO scoring elements loaded, robot on blocks or
 * safely pointed at a wall.
 *
 * The OpMode applies a series of fixed VOLTAGES (not powers - it divides by the
 * battery voltage), waits for the wheel to settle at each, records the speed,
 * then fits a line:  volts = kS + kV * speed.
 *
 * Copy the printed kS / kV into ShooterConstants.
 */
@TeleOp(name = "Shooter 1: Characterize kS/kV", group = "Shooter Tuning")
@Disabled
public class ShooterCharacterization extends LinearOpMode {

    // Volts to test. Stop below DESIGN_MIN_VOLTS so every step is reachable.
    private static final double[] TEST_VOLTS = {2.0, 3.5, 5.0, 6.5, 8.0, 9.5, 10.5};
    // Each step waits until the wheel has truly stopped accelerating (speed
    // changes < 1% over 0.5 s), at least MIN_SETTLE_SEC and at most MAX_SETTLE_SEC.
    // Single-motor shooters take roughly twice as long to settle as two-motor ones,
    // and a fixed short wait makes kV come out wrong.
    private static final double MIN_SETTLE_SEC = 1.5;
    private static final double MAX_SETTLE_SEC = 12.0;
    private static final double SETTLE_WINDOW_SEC = 0.5;
    private static final double SETTLE_FRACTION = 0.01;
    private static final double SAMPLE_SEC = 1.0;

    @Override
    public void runOpMode() {
        Shooter shooter = new Shooter(hardwareMap);

        telemetry.addLine("Shooter characterization");
        telemetry.addLine("Empty the shooter. Keep hands clear.");
        telemetry.addLine("Press START. Takes ~30-60 s.");
        telemetry.update();
        waitForStart();

        int n = TEST_VOLTS.length;
        double[] speeds = new double[n];
        boolean[] timedOut = new boolean[n];
        ElapsedTime t = new ElapsedTime();

        for (int i = 0; i < n && opModeIsActive(); i++) {
            double volts = TEST_VOLTS[i];
            t.reset();
            double sum = 0; int count = 0;
            boolean settled = false;
            double settleTime = 0, refSpeed = 0, refTime = 0;
            while (opModeIsActive()) {
                shooter.readOnly();
                double battery = shooter.getBatteryVolts();
                shooter.setRawPower(Math.min(1.0, volts / battery));
                double now = t.seconds();
                double v = shooter.getVelocityTps();

                if (!settled) {
                    if (now - refTime >= SETTLE_WINDOW_SEC) {
                        boolean steady = Math.abs(v - refSpeed) < SETTLE_FRACTION * Math.max(Math.abs(refSpeed), 1);
                        if ((now >= MIN_SETTLE_SEC && steady) || now >= MAX_SETTLE_SEC) {
                            settled = true;
                            settleTime = now;
                            timedOut[i] = !steady;
                        }
                        refSpeed = v; refTime = now;
                    }
                } else {
                    sum += v; count++;
                    if (now - settleTime >= SAMPLE_SEC) break;
                }

                telemetry.addData("Step", "%d / %d  (%.1f V)  %s", i + 1, n, volts,
                        settled ? "sampling" : "settling");
                telemetry.addData("Battery", "%.2f V", battery);
                telemetry.addData("Velocity", "%.0f tps (%.0f rpm)",
                        shooter.getVelocityTps(), shooter.getVelocityRpm());
                telemetry.update();
            }
            speeds[i] = count > 0 ? sum / count : 0;
        }
        shooter.setRawPower(0);

        boolean anyTimeout = false;
        for (boolean b : timedOut) anyTimeout |= b;

        // Least-squares fit: volts = kS + kV * speed
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int i = 0; i < n; i++) {
            sx += speeds[i]; sy += TEST_VOLTS[i];
            sxx += speeds[i] * speeds[i]; sxy += speeds[i] * TEST_VOLTS[i];
        }
        double denom = n * sxx - sx * sx;
        double kV = (n * sxy - sx * sy) / denom;
        double kS = (sy - kV * sx) / n;

        // R^2 - how well a straight line fits. Below ~0.99 = something is rubbing,
        // a belt is slipping, or the encoder sign is wrong.
        double meanY = sy / n, ssTot = 0, ssRes = 0;
        for (int i = 0; i < n; i++) {
            double pred = kS + kV * speeds[i];
            ssRes += Math.pow(TEST_VOLTS[i] - pred, 2);
            ssTot += Math.pow(TEST_VOLTS[i] - meanY, 2);
        }
        double r2 = 1 - ssRes / ssTot;

        double usable = ShooterConstants.DESIGN_MIN_VOLTS * ShooterConstants.HEADROOM_FRACTION;
        double maxSafe = (usable - kS) / kV;

        while (opModeIsActive()) {
            telemetry.addLine("=== RESULTS (copy into ShooterConstants) ===");
            telemetry.addData("kS", "%.4f", kS);
            telemetry.addData("kV", "%.6f", kV);
            telemetry.addData("R^2", "%.4f %s", r2, r2 < 0.99 ? "<-- CHECK MECHANISM" : "ok");
            telemetry.addLine();
            telemetry.addData("Max safe target @ %.1f V", "%.0f tps (%.0f rpm)",
                    ShooterConstants.DESIGN_MIN_VOLTS, maxSafe, ShooterConstants.tpsToRpm(maxSafe));
            telemetry.addLine("Targets above this WILL sag late in the match.");
            telemetry.addLine();
            for (int i = 0; i < n; i++) {
                telemetry.addData(String.format("%.1f V", TEST_VOLTS[i]), "%.0f tps", speeds[i]);
            }
            if (anyTimeout) telemetry.addLine("WARNING: a step never settled (speed kept drifting). Check for rubbing / overheating, or raise MAX_SETTLE_SEC.");
            double spec = ShooterConstants.specKv();
            telemetry.addData("Spec-sheet kV", "%.6f  (measured is %.0f%% of spec)", spec, 100 * kV / spec);
            if (kV > 0 && kV < 0.85 * spec)
                telemetry.addLine("kV LOWER than the motor can physically give: encoder is probably reading a different shaft, or wrong ticks. Check wiring.");
            if (kV > 1.3 * spec)
                telemetry.addLine("kV much HIGHER than spec: wheel didn't settle, heavy friction/rubbing, or a weak battery. Re-run.");
            if (kS > 1.0)
                telemetry.addLine("kS > 1 V: lots of friction (spec motor alone is ~0.3 V). Check bearings, belt tension, wheel rubbing.");
            if (kV <= 0) telemetry.addLine("kV <= 0: encoder direction is backwards. Flip LEADER_REVERSED.");
            telemetry.update();
            sleep(100);
        }
    }
}
