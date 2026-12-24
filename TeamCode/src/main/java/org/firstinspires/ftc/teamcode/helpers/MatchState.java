package org.firstinspires.ftc.teamcode.helpers;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.vision.Alliance;

/**
 * What the Autonomous hands over to TeleOp: the alliance it ran for and where the robot finished.
 * Statics live on in the robot controller app between OpModes (until it restarts), so TeleOp can
 * start with the right alliance and pose. Empty if no auto has run since the app started.
 *
 * It also remembers when it was saved, so TeleOp can show the driver how old the pose is and let
 * them throw away a stale one from an earlier match.
 */
public class MatchState {
    private static Alliance alliance;
    private static Pose pose;
    private static long savedNanos;

    private MatchState() {
    }

    /**
     * Call at the end of an auto. The robot may still be moving, so TeleOps start from
     * AutoHandover.restingPose(), which finds where it stopped.
     */
    public static void save(Alliance endAlliance, Pose endPose) {
        alliance = endAlliance;
        pose = endPose;
        savedNanos = System.nanoTime();
    }

    /** The last auto's alliance, or null if none has run. */
    public static Alliance alliance() {
        return alliance;
    }

    /** Where the robot was in the last auto's final loop, or null if none has run. */
    public static Pose pose() {
        return pose;
    }

    /**
     * Where the robot stopped after the last auto, or the fallback (a TeleOp's default pose) if none
     * has run. Call it in INIT, before the follower is made (see AutoHandover).
     */
    public static Pose restingPoseOr(HardwareMap hardwareMap, Pose fallback) {
        return pose != null ? AutoHandover.restingPose(hardwareMap, pose) : fallback;
    }

    /** Seconds since the last save, or NaN if nothing has been saved. */
    public static double ageSeconds() {
        if (pose == null) return Double.NaN;
        return (System.nanoTime() - savedNanos) / 1e9;
    }

    /** Forget the saved state (used by tests; the app clears it by restarting). */
    public static void clear() {
        alliance = null;
        pose = null;
        savedNanos = 0;
    }
}
