package org.firstinspires.ftc.teamcode.vision;

/**
 * Where a HIVE's eight AprilTags are for any tilt, from the field CAD (the same for red and blue).
 *
 * All eight are in one flat plane, which turns about the HIVE's axle as it tips. In metres from the
 * axle's middle: x along the axle (to the right as seen from the audience), y up, z towards the audience.
 */
final class HiveGeometry {
    /** The tilt with a CELL fully up. A tip is twice this. */
    static final double REST_DEGREES = 30.0;
    static final double AXLE_HEIGHT = 1.1163;
    /** From the axle to the tag centres, along the plane and out of its face. */
    static final double TAG_ALONG = 0.3624, TAG_OUT = 0.0389;
    static final double TAG_SIZE = 0.0825;
    /** Tag centres along the axle, left to right as printed. */
    private static final double[] TAG_ACROSS = {-0.1651, -0.0699, 0.0699, 0.1651};

    private HiveGeometry() {
    }

    /** 1 for the audience CELL, -1 for the scoring CELL, whose tags are turned half a turn. */
    static int side(HiveTarget.Cell cell) {
        return cell == HiveTarget.Cell.AUDIENCE ? 1 : -1;
    }

    /**
     * A point on a tag, as {across, along} in the plane.
     *
     * @param index the tag's place in its CELL, 0 to 3
     * @param right metres right of the tag's centre as printed
     * @param up    metres above it
     */
    static double[] inPlane(HiveTarget.Cell cell, int index, double right, double up) {
        int side = side(cell);
        return new double[] {side * (TAG_ACROSS[index] + right), side * (TAG_ALONG + up)};
    }
}
