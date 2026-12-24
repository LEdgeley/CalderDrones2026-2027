package org.firstinspires.ftc.teamcode.vision;

/** Which way our HIVE was tilted in one camera image. */
public class HiveReading {
    /**
     * The HIVE's tilt in degrees: HiveGeometry.REST_DEGREES (30) with the audience CELL up, -30 with the
     * scoring CELL up, and in between during a tip.
     */
    public final double tiltDegrees;
    /** How far out it could be (one standard deviation, degrees). */
    public final double sdDegrees;
    /** Which image it's from: the same number means the same image. */
    public final long frame;
    /** When the image was captured (System.nanoTime()). */
    public final long captureNanos;

    public HiveReading(double tiltDegrees, double sdDegrees, long frame, long captureNanos) {
        this.tiltDegrees = tiltDegrees;
        this.sdDegrees = sdDegrees;
        this.frame = frame;
        this.captureNanos = captureNanos;
    }
}
