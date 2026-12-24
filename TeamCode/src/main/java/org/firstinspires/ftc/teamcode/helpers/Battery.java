package org.firstinspires.ftc.teamcode.helpers;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.function.LongSupplier;

/**
 * The battery voltage, shared by everything that corrects for it. It isn't in the bulk read, so each
 * reading is a separate request to the hub and takes loop time: it's read at most every
 * READ_INTERVAL_SECONDS, however many parts of the robot ask.
 */
public class Battery {
    private static final double READ_INTERVAL_SECONDS = 0.1;

    private static HardwareMap sharedMap;
    private static Battery shared;

    private final VoltageSensor sensor;  // null if there's no hub to read it from
    private final LongSupplier clock;  // nanoseconds
    private double volts = Double.NaN;
    private long readAtNanos;

    /** The one for this robot. */
    public static synchronized Battery of(HardwareMap hardwareMap) {
        if (shared == null || sharedMap != hardwareMap) {
            sharedMap = hardwareMap;
            shared = new Battery(hardwareMap, System::nanoTime);
        }
        return shared;
    }

    /** One of its own, for tests: takes the clock, in nanoseconds. */
    public Battery(HardwareMap hardwareMap, LongSupplier clock) {
        this.clock = clock;
        sensor = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
    }

    /** The voltage, at most READ_INTERVAL_SECONDS old. NaN if there's no hub to read it from. */
    public double volts() {
        if (sensor == null) return Double.NaN;
        long now = clock.getAsLong();
        if (Double.isNaN(volts) || now - readAtNanos >= READ_INTERVAL_SECONDS * 1e9) {
            volts = sensor.getVoltage();
            readAtNanos = now;
        }
        return volts;
    }
}
