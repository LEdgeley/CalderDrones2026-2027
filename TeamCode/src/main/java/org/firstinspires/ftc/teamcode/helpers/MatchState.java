package org.firstinspires.ftc.teamcode.helpers;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.vision.Alliance;

/**
 * What the Autonomous hands over to TeleOp: the alliance it ran for and where the robot finished.
 * Statics live on in the robot controller app between OpModes (until it restarts), so TeleOp can
 * start with the right alliance and pose. Empty if no auto has run since the app started.
 *
 * A TeleOp that follows an auto keeps the pose up to date (saveFromTeleOp), so that if it is
 * restarted during the match it starts from where the robot is. A TeleOp with no auto before it
 * saves nothing, so in practice each run starts from the default pose.
 *
 * It also remembers when it was saved: a pose older than maxAgeSeconds is probably from an earlier
 * match, so TeleOps don't use it unless the driver asks for it.
 */
@Configurable
public class MatchState {
    /**
     * Seconds after which a saved pose is too old to use without the driver asking. A TeleOp saves
     * all the time it runs, so within a match a pose is only ever as old as the gap between OpModes.
     */
    public static double maxAgeSeconds = 180;

    private static Alliance alliance;
    private static Pose pose;
    private static boolean fromTeleOp;
    private static long savedNanos;

    private MatchState() {
    }

    /**
     * Call at the end of an auto. The robot may still be moving, so TeleOps start from
     * AutoHandover.restingPose(), which finds where it stopped.
     */
    public static void save(Alliance endAlliance, Pose endPose) {
        save(endAlliance, endPose, false);
    }

    /** Call every loop of a TeleOp that followed an auto (hasRecentPose() was true in INIT). */
    public static void saveFromTeleOp(Alliance teleOpAlliance, Pose currentPose) {
        save(teleOpAlliance, currentPose, true);
    }

    private static void save(Alliance newAlliance, Pose newPose, boolean teleOp) {
        alliance = newAlliance;
        pose = newPose;
        fromTeleOp = teleOp;
        savedNanos = System.nanoTime();
    }

    /** Whether a pose has been saved recently enough to be from this match. */
    public static boolean hasRecentPose() {
        return pose != null && ageSeconds() <= maxAgeSeconds;
    }

    /** What the saved pose is, for telemetry. */
    public static String description() {
        return fromTeleOp ? "where the last TeleOp stopped" : "where the auto finished";
    }

    /** The alliance last saved, or null if no auto has run. */
    public static Alliance alliance() {
        return alliance;
    }

    /** Where the robot was in the final loop of the last auto, or of a TeleOp after it. Null if no auto has run. */
    public static Pose pose() {
        return pose;
    }

    /**
     * Where the robot stopped after the saved pose, however old, or the fallback if there is none.
     * Call it in INIT, before the follower is made (see AutoHandover).
     */
    public static Pose restingPoseOr(HardwareMap hardwareMap, Pose fallback) {
        return pose != null ? AutoHandover.restingPose(hardwareMap, pose) : fallback;
    }

    /** As restingPoseOr(), but the fallback (a TeleOp's default pose) is used if the saved pose isn't recent. */
    public static Pose recentRestingPoseOr(HardwareMap hardwareMap, Pose fallback) {
        return hasRecentPose() ? restingPoseOr(hardwareMap, fallback) : fallback;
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
        fromTeleOp = false;
        savedNanos = 0;
    }
}
