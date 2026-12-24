package org.firstinspires.ftc.teamcode.commands;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.vision.HiveTarget;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;

/**
 * Whether the flywheels have a distance worth shooting on: the camera is up and settled, and either
 * has our tags in view (so the RPM tables have the camera's distance) or has seen none for
 * tagWaitSeconds (then the odometry RPM is used). Call update() every loop.
 */
@Configurable
public class ShotReadiness {
    /** With the camera up but no tags in view for this long, shoot on the odometry RPM. */
    public static double tagWaitSeconds = 0.75;
    /** Tags out of view for less than this still count as in view, so a missed image or two doesn't hold up a shot. */
    public static double tagDropoutSeconds = 0.25;

    private boolean settled = false;
    private boolean tagsSeen = false;  // since the camera settled
    private long settledNanos;
    /** When the tags were last in view, or when the camera settled if they haven't been since. */
    private long lookingSinceNanos;

    private boolean ready = false;
    private boolean fromTags = false;

    public void update(LimelightCamera camera, HiveTarget target) {
        update(camera, target, System.nanoTime());
    }

    /** As update(), with the time given, so tests can control it. */
    void update(LimelightCamera camera, HiveTarget target, long nowNanos) {
        // With no camera there's nothing to settle: odometry is all there is
        if (camera.isAvailable() && (camera.getMode() != LimelightCamera.Mode.TAGS || !camera.isSettled())) {
            settled = false;
            ready = false;
            fromTags = false;
            return;
        }
        if (!settled) {
            settled = true;
            tagsSeen = false;
            settledNanos = nowNanos;
            lookingSinceNanos = nowNanos;
        }
        if (target != null && target.captureNanos > settledNanos) {
            tagsSeen = true;
            lookingSinceNanos = nowNanos;
        }
        double secondsWithoutTags = (nowNanos - lookingSinceNanos) / 1e9;
        fromTags = tagsSeen && secondsWithoutTags <= tagDropoutSeconds;
        ready = fromTags || secondsWithoutTags > tagWaitSeconds;
    }

    public boolean isReady() {
        return ready;
    }

    /** Whether the distance is the camera's (tags in view, or only just lost) rather than odometry's. */
    public boolean fromTags() {
        return fromTags;
    }

    /** Whether it has stopped waiting for tags, so shots go on odometry until some are seen. */
    public boolean hasGivenUpOnTags() {
        return ready && !fromTags;
    }
}
