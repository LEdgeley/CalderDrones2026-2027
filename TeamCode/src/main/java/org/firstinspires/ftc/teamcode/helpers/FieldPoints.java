package org.firstinspires.ftc.teamcode.helpers;

import com.pedropathing.math.Pose;

/** Turns a point measured from the robot into a point on the field. */
public final class FieldPoints {
    private FieldPoints() {
    }

    /**
     * {x, y} on the field, in Pedro inches, of a point given in metres from the robot's centre.
     *
     * @param pose    the robot's pose (Pedro field frame)
     * @param forward metres in front of the robot's centre
     * @param left    metres to the left of it
     */
    public static double[] fromRobot(Pose pose, double forward, double left) {
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        return new double[] {
                pose.x() + Units.metresToInches(forward * cos - left * sin),
                pose.y() + Units.metresToInches(forward * sin + left * cos)};
    }
}
