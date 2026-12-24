package org.firstinspires.ftc.teamcode.vision;

/**
 * Where the centre of the target CELL's open face is, relative to the robot, at the moment the
 * Limelight captured the image.
 *
 * Robot frame: +X forward, +Y left, +Z up, origin at the robot's centre of rotation. Metres and radians.
 */
public class HiveTarget {
    public enum Cell { SCORING, AUDIENCE }

    /** Which CELL of our HIVE the target is. */
    public final Cell cell;
    /** Target position in the robot frame. */
    public final double x, y, z;
    /** How many of the CELL's tags were averaged. */
    public final int tagCount;
    /** The largest tag in view, which chose the CELL. */
    public final int largestTagId;
    /** Age of the camera result in milliseconds. */
    public final long stalenessMs;
    /** Which camera frame this came from: the same number means the same image. */
    public final long frame;
    /** When the image was captured (System.nanoTime()), for pairing it with the robot's pose then. */
    public final long captureNanos;

    public HiveTarget(Cell cell, double x, double y, double z, int tagCount, int largestTagId, long stalenessMs,
                      long frame, long captureNanos) {
        this.cell = cell;
        this.x = x;
        this.y = y;
        this.z = z;
        this.tagCount = tagCount;
        this.largestTagId = largestTagId;
        this.stalenessMs = stalenessMs;
        this.frame = frame;
        this.captureNanos = captureNanos;
    }

    /** Angle from the robot's forward direction to the target, positive to the left (CCW). */
    public double bearing() {
        return Math.atan2(y, x);
    }

    /** Horizontal distance from the robot's centre to the target. */
    public double horizontalDistance() {
        return Math.hypot(x, y);
    }

    /** Horizontal distance from a point on the robot (e.g. a launcher axle) to the target. */
    public double horizontalDistanceFrom(double forward, double left) {
        return Math.hypot(x - forward, y - left);
    }
}
