package org.firstinspires.ftc.teamcode.helpers;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.function.DoubleSupplier;

/**
 * Finds where the robot came to rest after the Autonomous, for a TeleOp to start from.
 *
 * MatchState has the pose from the auto's last loop, but the robot can still be turning or rolling
 * then: the motors are cut and it coasts. The Pinpoint keeps tracking between OpModes, in the field
 * coordinates the auto gave it, so it knows where the robot really stopped.
 *
 * Call restingPose() in INIT before the follower is made. Making the follower recalibrates the
 * Pinpoint's IMU, which needs the robot still, so this also waits (briefly) for it to stop.
 */
public class AutoHandover {
    /** Slower than this (inches/s and radians/s) counts as stopped. */
    static final double STILL_INCHES_PER_SECOND = 0.5;
    static final double STILL_RADIANS_PER_SECOND = 0.05;
    /** This many slow readings in a row, READ_INTERVAL_MS apart, and the robot has stopped. */
    static final int STILL_READINGS = 5;
    static final long READ_INTERVAL_MS = 20;
    /** Give up waiting after this long (another robot may be pushing ours) and use the latest reading. */
    static final double MAX_WAIT_SECONDS = 1.5;
    /**
     * Further than this from the auto's saved pose is more than coasting: the Pinpoint was reset or
     * another OpMode has driven since, so its pose isn't the auto's and the saved one is used.
     * From full speed (58 in/s, slowing at 55 in/s^2) the robot rolls about 31 inches.
     */
    static final double MAX_COAST_INCHES = 36;

    /** Thread.sleep(), swapped out in the tests. */
    interface Sleeper {
        void sleep(long ms) throws InterruptedException;
    }

    private AutoHandover() {
    }

    /** Where the robot stopped after the auto that saved this pose, or the saved pose if the Pinpoint can't say. */
    public static Pose restingPose(HardwareMap hardwareMap, Pose saved) {
        GoBildaPinpointDriver pinpoint = Devices.get(hardwareMap, GoBildaPinpointDriver.class,
                Constants.localizerConfig.name.get());
        if (pinpoint == null) return saved;
        try {
            Pose rest = restingPose(pinpoint, saved, () -> System.nanoTime() / 1e9, Thread::sleep);
            RobotLog.ii("AutoHandover", "Auto saved %s, starting from %s", saved, rest);
            return rest;
        } catch (RuntimeException e) {
            RobotLog.ww("AutoHandover", "Using the auto's saved pose: %s", e.getMessage());
            return saved;
        }
    }

    static Pose restingPose(GoBildaPinpointDriver pinpoint, Pose saved, DoubleSupplier clock, Sleeper sleeper) {
        double giveUpAt = clock.getAsDouble() + MAX_WAIT_SECONDS;
        Pose latest = null;
        int still = 0;
        while (true) {
            pinpoint.update();
            // A bad read leaves the driver's old values in place, so it says nothing new
            if (pinpoint.getDeviceStatus() == DeviceStatus.READY) {
                latest = new Pose(pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                        pinpoint.getHeading(AngleUnit.RADIANS));
                still = isStill(pinpoint) ? still + 1 : 0;
            } else {
                still = 0;
            }
            if (still >= STILL_READINGS || clock.getAsDouble() >= giveUpAt) break;
            try {
                sleeper.sleep(READ_INTERVAL_MS);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        }
        // (written so that a NaN distance also gives the saved pose)
        return latest != null && latest.distance(saved) <= MAX_COAST_INCHES ? latest : saved;
    }

    private static boolean isStill(GoBildaPinpointDriver pinpoint) {
        double speed = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
        return speed < STILL_INCHES_PER_SECOND
                && Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS)) < STILL_RADIANS_PER_SECOND;
    }
}
