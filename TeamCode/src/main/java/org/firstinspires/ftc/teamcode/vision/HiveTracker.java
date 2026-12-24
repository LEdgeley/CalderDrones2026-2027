package org.firstinspires.ftc.teamcode.vision;

import com.bylazar.configurables.annotations.Configurable;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Keeps track of which of our HIVE's CELLs is up, from the tilt the camera sees (HiveReading).
 *
 * Only two things count as a tip: seeing the HIVE's tilt change, or seeing the other CELL up. Losing
 * sight of the tags never does: the robot may have turned away, or something may be in the way. The
 * CELL last seen up is remembered, but it only counts as confirmed while the camera can see it.
 *
 * Call update() every loop.
 */
@Configurable
public class HiveTracker {
    /** What's known about one CELL right now. */
    public enum Status {
        /** The camera can see it's up and still. */
        UP,
        /** Not seen just now, or not for long enough to be sure. */
        UNSURE,
        /** The camera can see it's down, or that the HIVE is tipping. */
        DOWN
    }

    /** The HIVE has started to tip once it has turned this far (degrees) from where it was resting. */
    public static double tipDegrees = 5.0;
    /** A CELL is up when the HIVE is within this (degrees) of fully tilted its way... */
    public static double upWithinDegrees = 7.0;
    /** ...and has been turning slower than this (degrees/s)... */
    public static double stillDegreesPerSecond = 8.0;
    /** ...over this long. */
    public static double confirmSeconds = 0.25;
    /** Out of sight for longer than this, nothing is confirmed. A missed image or two doesn't matter. */
    public static double dropoutSeconds = 0.25;
    /** Readings less certain than this (degrees, one standard deviation) are ignored. */
    public static double maxSdDegrees = 6.0;

    /** Images needed to confirm a CELL is up, and to go by the middle one's tilt. */
    private static final int CONFIRM_IMAGES = 4, MIDDLE_OF = 3;
    /** Weight of a new reading in the resting tilt, so it settles on this camera's own error. */
    private static final double REST_WEIGHT = 0.005;

    /** The latest readings, oldest first, since the tags were last out of sight. */
    private final List<HiveReading> recent = new ArrayList<>();
    private long lastFrame = -1;
    private long seenNanos;

    /** The CELL last confirmed up, or null if none has been, or the HIVE has moved since. */
    private HiveTarget.Cell lastUp;
    /** Whether lastUp is still in sight and hasn't moved. */
    private boolean confirmed = false;
    /** The tilt lastUp is resting at. */
    private double restDegrees;
    /** The HIVE has been seen to move, and has been in sight since without a CELL being confirmed up. */
    private boolean moved = false;
    /** The HIVE was moving when it was last in sight. */
    private boolean lostMoving = false;

    /** Forget everything, for a different HIVE. */
    public void reset() {
        recent.clear();
        lastFrame = -1;
        lastUp = null;
        confirmed = false;
        moved = false;
        lostMoving = false;
    }

    /** @param reading the latest image's, or null if there's none. The same image can be given again. */
    public void update(HiveReading reading) {
        update(reading, System.nanoTime());
    }

    /** As update(), with the time given, so tests can control it. */
    void update(HiveReading reading, long nowNanos) {
        if (!recent.isEmpty() && seconds(seenNanos, nowNanos) > dropoutSeconds) {
            // The HIVE may move while it's out of sight, so start again when it's back
            recent.clear();
            confirmed = false;
            lostMoving = moved;
            moved = false;
        }
        if (reading == null || reading.frame == lastFrame || reading.sdDegrees > maxSdDegrees) return;
        lastFrame = reading.frame;
        seenNanos = nowNanos;
        recent.add(reading);
        while (seconds(recent.get(0).captureNanos, reading.captureNanos) > 2 * confirmSeconds) recent.remove(0);
        if (confirmed) checkForTip(reading);
        if (!confirmed) confirm();
    }

    private void checkForTip(HiveReading newest) {
        if (Math.abs(middleTilt() - restDegrees) > Math.max(tipDegrees, 3 * newest.sdDegrees)) {
            confirmed = false;
            moved = true;
            lastUp = null;
        } else {
            restDegrees += REST_WEIGHT * (newest.tiltDegrees - restDegrees);
        }
    }

    /** Confirms the CELL that's up, if the readings are long enough, still enough and far enough over. */
    private void confirm() {
        int n = recent.size();
        long first = recent.get(0).captureNanos;
        if (n < CONFIRM_IMAGES || seconds(first, recent.get(n - 1).captureNanos) < confirmSeconds) return;
        double meanTime = 0, meanTilt = 0;
        for (HiveReading r : recent) {
            meanTime += seconds(first, r.captureNanos) / n;
            meanTilt += r.tiltDegrees / n;
        }
        double sumTT = 0, sumTilt = 0;
        for (HiveReading r : recent) {
            double t = seconds(first, r.captureNanos) - meanTime;
            sumTT += t * t;
            sumTilt += t * (r.tiltDegrees - meanTilt);
        }
        double turnRate = sumTilt / sumTT;
        if (Math.abs(turnRate) > stillDegreesPerSecond || Math.abs(meanTilt) < upFromDegrees()) return;
        lastUp = meanTilt > 0 ? HiveTarget.Cell.AUDIENCE : HiveTarget.Cell.SCORING;
        restDegrees = meanTilt;
        confirmed = true;
        moved = false;
        lostMoving = false;
    }

    /** The middle tilt of the last few images, so one bad image can't look like a tip. */
    private double middleTilt() {
        int n = Math.min(MIDDLE_OF, recent.size());
        double[] tilts = new double[n];
        for (int i = 0; i < n; i++) tilts[i] = recent.get(recent.size() - 1 - i).tiltDegrees;
        Arrays.sort(tilts);
        return tilts[n / 2];
    }

    private static double upFromDegrees() {
        return HiveGeometry.REST_DEGREES - upWithinDegrees;
    }

    /** What's known about one of our CELLs right now. */
    public Status status(HiveTarget.Cell cell) {
        if (confirmed && lastUp == cell) return Status.UP;
        if (confirmed || moved) return Status.DOWN;
        if (recent.size() < MIDDLE_OF) return Status.UNSURE;
        return HiveGeometry.side(cell) * middleTilt() < upFromDegrees() ? Status.DOWN : Status.UNSURE;
    }

    /** Whether our HIVE's tags are in sight (or only just out of it). */
    public boolean isInView() {
        return !recent.isEmpty();
    }

    /** The CELL last seen up, or null if that isn't known. It may have tipped since if it's out of sight. */
    public HiveTarget.Cell lastSeenUp() {
        return lastUp;
    }

    /** For telemetry: which CELL is up, and how sure that is. */
    public String describe() {
        if (confirmed) return String.format("%s up (tilt %.0f deg)", lastUp, middleTilt());
        if (isInView()) return String.format("%s (tilt %.0f deg)", moved ? "TIPPING" : "checking", middleTilt());
        if (lostMoving) return "not in view, tipping when last seen";
        return lastUp == null ? "not seen yet" : "not in view, " + lastUp + " up when last seen";
    }

    private static double seconds(long fromNanos, long toNanos) {
        return (toNanos - fromNanos) / 1e9;
    }
}
