package org.firstinspires.ftc.teamcode.launch;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.helpers.Units;

/**
 * Flies a shot in three dimensions, separately from LaunchModel's two, with the robot's own velocity
 * and turn added as the ball leaves. It's the BIOBUZZ sim's flight model (BallFlight and CellTarget)
 * without the HIVE to clip. For the tests and MovingOddsGenerator.
 */
class ShotSimulator {
    private static final double DT = 0.001;
    private static final double FACE_ELEVATION = Math.toRadians(29.317);
    private static final double CAMERA_POINT_IN_FRONT = 0.0193, FACE_HALF_DEPTH = 0.0256;

    /** The launchers' toe-in (degrees, anticlockwise), from the robot's CAD: the sim's Data/robot.json. */
    static double toeDegrees(LaunchModel.Launcher launcher) {
        return launcher == LaunchModel.Launcher.POLLEN ? 6.5 : -5.0;
    }

    /** How far a shot is from what was asked for. */
    static class Error {
        static final Error NONE = new Error(0, 0, 0);
        final double speed, elevation, azimuth;

        /** Speed as a fraction, angles in degrees. */
        Error(double speed, double elevation, double azimuth) {
            this.speed = speed;
            this.elevation = elevation;
            this.azimuth = azimuth;
        }
    }

    /** Where (field x, y in metres) the ball comes down through the CELL face's height. */
    static double[] land(LaunchModel.Launcher launcher, double rpm, Pose pose, Velocity velocity) {
        Ball ball = new Ball(launcher, rpm, Error.NONE, pose, velocity);
        for (int i = 0; i < 3000; i++) {
            ball.step();
            if (ball.vz < 0 && ball.z <= LaunchModel.FACE_HEIGHT) return new double[] {ball.x, ball.y};
        }
        throw new AssertionError("never came down");
    }

    /** Whether it enters the CELL whose target point is at the field's origin and whose opening faces -y. */
    static boolean scores(LaunchModel.Launcher launcher, double rpm, Error error, Pose pose, Velocity velocity) {
        double nY = -Math.cos(FACE_ELEVATION), nZ = Math.sin(FACE_ELEVATION);
        double centreY = -CAMERA_POINT_IN_FRONT * nY, centreZ = LaunchModel.FACE_HEIGHT - CAMERA_POINT_IN_FRONT * nZ;
        Ball ball = new Ball(launcher, rpm, error, pose, velocity);
        double plane = FACE_HALF_DEPTH;  // the front face first, then the back one
        for (int i = 0; i < 3000 && ball.z > ball.radius; i++) {
            double x = ball.x, y = ball.y, z = ball.z;
            ball.step();
            double from = (y - centreY) * nY + (z - centreZ) * nZ - plane;
            double to = (ball.y - centreY) * nY + (ball.z - centreZ) * nZ - plane;
            if (from <= 0 || to > 0) continue;
            double f = from / (from - to);
            double crossY = y + (ball.y - y) * f - centreY, crossZ = z + (ball.z - z) * f - centreZ;
            double w = crossY * nZ - crossZ * nY;  // up the face
            if (!LaunchModel.fits(x + (ball.x - x) * f, w, ball.vx, ball.vy * nZ - ball.vz * nY,
                    ball.vy * nY + ball.vz * nZ, ball.radius)) return false;
            if (plane < 0) return true;
            plane = -FACE_HALF_DEPTH;
        }
        return false;
    }

    private static class Ball {
        final double radius, drag, lift, cos, sin;
        double x, y, z, vx, vy, vz;

        Ball(LaunchModel.Launcher l, double rpm, Error error, Pose pose, Velocity velocity) {
            radius = l.ballDiameter / 2;
            double area = Math.PI * radius * radius;
            drag = 0.5 * 1.225 * LaunchModel.dragCoefficient * area / l.ballMass;
            lift = 0.5 * 1.225 * LaunchModel.liftCoefficient * area / l.ballMass;

            double c = Math.cos(pose.heading()), s = Math.sin(pose.heading());
            double axleX = l.axleForward * c - l.axleLeft * s, axleY = l.axleForward * s + l.axleLeft * c;
            double direction = pose.heading() + Math.toRadians(toeDegrees(l) + error.azimuth);
            cos = Math.cos(direction);
            sin = Math.sin(direction);
            double angle = Math.toRadians(l.angleDeg + error.elevation);
            double reach = LaunchModel.FLYWHEEL_DIAMETER / 2 + radius;
            double forward = reach * Math.sin(angle) + l.runout * Math.cos(angle);
            x = Units.inchesToMetres(pose.x()) + axleX + forward * cos;
            y = Units.inchesToMetres(pose.y()) + axleY + forward * sin;
            z = l.axleHeight - reach * Math.cos(angle) + l.runout * Math.sin(angle);

            double exit = LaunchModel.exitSpeed(rpm) * (1 + error.speed);
            vx = exit * Math.cos(angle) * cos + Units.inchesToMetres(velocity.vx) - velocity.omega * axleY;
            vy = exit * Math.cos(angle) * sin + Units.inchesToMetres(velocity.vy) + velocity.omega * axleX;
            vz = exit * Math.sin(angle);
        }

        void step() {
            double speed = Math.sqrt(vx * vx + vy * vy + vz * vz);
            double along = vx * cos + vy * sin;  // topspin lifts square to the motion, in the launcher's plane
            double ax = -drag * speed * vx + lift * speed * vz * cos;
            double ay = -drag * speed * vy + lift * speed * vz * sin;
            double az = -9.81 - drag * speed * vz - lift * speed * along;
            vx += ax * DT;
            vy += ay * DT;
            vz += az * DT;
            x += vx * DT;
            y += vy * DT;
            z += vz * DT;
        }
    }
}
