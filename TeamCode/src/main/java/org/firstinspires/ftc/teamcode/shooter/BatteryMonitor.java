package org.firstinspires.ftc.teamcode.shooter;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Reads battery voltage on a schedule and low-pass filters it.
 *
 * Reading the voltage sensor costs a hub transaction (a few ms), so we do not
 * read it every loop. We also filter it, because the raw reading dips sharply
 * whenever the drivetrain accelerates and we don't want the shooter power to
 * jitter with every joystick flick.
 */
public class BatteryMonitor {
    private final VoltageSensor sensor;
    private final ElapsedTime timer = new ElapsedTime();

    /** How often to actually read the sensor (seconds). */
    public double readPeriod = 0.05;
    /** 0..1, how much of each new reading to blend in. Higher = faster response. */
    public double alpha = 0.3;

    private double filtered;
    private double lastRaw;

    public BatteryMonitor(HardwareMap hardwareMap) {
        VoltageSensor best = null;
        double bestV = Double.POSITIVE_INFINITY;
        // Use the lowest positive reading across hubs (most conservative).
        for (VoltageSensor vs : hardwareMap.voltageSensor) {
            double v = vs.getVoltage();
            if (v > 0 && v < bestV) { bestV = v; best = vs; }
        }
        if (best == null) throw new IllegalStateException("No voltage sensor found");
        sensor = best;
        filtered = bestV;
        lastRaw = bestV;
        timer.reset();
    }

    /** Call once per loop. Returns filtered volts. */
    public double update() {
        if (timer.seconds() >= readPeriod) {
            timer.reset();
            double v = sensor.getVoltage();
            if (v > 6.0) {             // ignore glitch readings
                lastRaw = v;
                filtered += alpha * (v - filtered);
            }
        }
        return filtered;
    }

    public double getFiltered() { return filtered; }
    public double getLastRaw() { return lastRaw; }
}
