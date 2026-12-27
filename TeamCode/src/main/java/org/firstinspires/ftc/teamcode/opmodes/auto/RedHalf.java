package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.drive.CollectAssist;
import org.firstinspires.ftc.teamcode.helpers.Units;

import java.util.ArrayList;
import java.util.List;

/**
 * Where a red auto can go: everywhere on red's half that is clear of the centre line and the HIVE's legs.
 *
 * Pedro field frame, inches: x = 0 is the red wall and x = 72 the centre line. y = 0 is the audience wall.
 * The robot is taken to be a rectangle, with the intake's arms making it longer at the front when they're out.
 */
@Configurable
public final class RedHalf {
    public static final double CENTRE_LINE = 72.0;
    /** No part of the robot is ever planned to go past this x: 4 in short of the centre line. */
    public static double planLimitX = 68.0;
    /** If any part of the robot does get past this x (it has been pushed, say), it backs away. */
    public static double backAwayX = 69.5;

    // The robot, from its centre (inches)
    public static double halfWidth = 8.9;
    public static double backReach = 8.9;
    public static double frontReach = 8.9;
    /** With the intake's arms out. PLACEHOLDER: the most the rules allow (24 in long in all) until it's measured. */
    public static double frontReachDeployed = 15.1;

    // The HIVE's legs and foot bar nearest the red wall, from the field CAD, and all that's behind them
    private static final double LEGS_X = 47.0, LEGS_MIN_Y = 52.5, LEGS_MAX_Y = 91.5;

    // The red LOADING ZONE with its tape, from the field CAD
    private static final double ZONE_MAX_X = 12.9, ZONE_MIN_Y = 95.9, ZONE_MAX_Y = 118.6;
    /** A wall the robot is this close to (inches) may be touching it, which loses LEAVE at the end of AUTO. */
    public static double wallGap = 1.5;
    private static final double FIELD = 144;
    /** Count as parked only when this far into the LOADING ZONE (inches), as odometry drifts. */
    public static double parkedDepth = 2.0;

    /** The way past the HIVE, between it and the red wall's FLOWER. */
    private static final double[][] CORRIDOR = {{28, 44}, {26, 72}, {28, 100}};

    /** The same, for when our partner's robot is standing against the red wall there: midway between it and the HIVE's legs. */
    private static final double[][] NARROW_CORRIDOR = {{32, 52}, {33.5, 72}, {32, 92}};

    // Balls to leave alone: in the red FLOWERS (at {0, 48.6} and {48.6, 144}), and hard in a corner
    private static final double[][] FLOWERS = {{3.5, 48.6}, {48.6, 140.5}};
    private static final double FLOWER_RADIUS = 7.0, CORNER = 9.0;

    private RedHalf() {
    }

    /** The robot's corners on the field, anticlockwise. */
    static double[][] corners(Pose pose, boolean deployed) {
        double front = deployed ? frontReachDeployed : frontReach;
        double[][] local = {{front, halfWidth}, {-backReach, halfWidth}, {-backReach, -halfWidth}, {front, -halfWidth}};
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        double[][] out = new double[4][];
        for (int i = 0; i < 4; i++) {
            out[i] = new double[] {pose.x() + local[i][0] * cos - local[i][1] * sin,
                    pose.y() + local[i][0] * sin + local[i][1] * cos};
        }
        return out;
    }

    /** The furthest any part of the robot reaches towards blue's half. */
    public static double reachX(Pose pose, boolean deployed) {
        double most = Double.NEGATIVE_INFINITY;
        for (double[] corner : corners(pose, deployed)) most = Math.max(most, corner[0]);
        return most;
    }

    /** Whether the robot can be planned to be here: clear of the centre line and the HIVE's legs. */
    public static boolean isClear(Pose pose, boolean deployed) {
        return reachX(pose, deployed) <= planLimitX
                && !overlaps(pose, deployed, LEGS_X, LEGS_MIN_Y, CENTRE_LINE, LEGS_MAX_Y);
    }

    /** Whether the robot is parked: partly in the red LOADING ZONE. */
    public static boolean isParked(Pose pose) {
        return overlaps(pose, false, 0, ZONE_MIN_Y + parkedDepth, ZONE_MAX_X - parkedDepth, ZONE_MAX_Y - parkedDepth);
    }

    /** Whether the robot may be touching the field's wall. */
    static boolean isAtWall(Pose pose) {
        for (double[] corner : corners(pose, false)) {
            if (Math.min(corner[0], corner[1]) < wallGap || corner[1] > FIELD - wallGap) return true;
        }
        return false;
    }

    /** Whether the robot can turn on the spot (the short way) from its heading to this one. */
    static boolean canTurn(Pose pose, double heading, boolean deployed) {
        double turn = Angle.normalizeSigned(heading - pose.heading());
        int steps = (int) Math.ceil(Math.abs(turn) / Math.toRadians(5)) + 1;
        for (int i = 0; i <= steps; i++) {
            if (!isClear(new Pose(pose.x(), pose.y(), pose.heading() + turn * i / steps), deployed)) return false;
        }
        return true;
    }

    /**
     * For CollectAssist: how far the robot would drive to get this ball and then go on to the point
     * {onwardX, onwardY}, so it prefers balls on its way. Infinite for a ball it can't get while keeping
     * clear of the centre line and the HIVE, one in a FLOWER and one in a corner.
     */
    static CollectAssist.BallCost costGoingOnTo(double onwardX, double onwardY) {
        return (robot, x, y) -> {
            for (double[] flower : FLOWERS) {
                if (Math.hypot(x - flower[0], y - flower[1]) < FLOWER_RADIUS) return Double.POSITIVE_INFINITY;
            }
            if (x < CORNER && (y < CORNER || y > 144 - CORNER)) return Double.POSITIVE_INFINITY;

            // CollectAssist turns to face the ball, then drives straight over it
            double distance = Math.hypot(x - robot.x(), y - robot.y());
            double heading = Math.atan2(y - robot.y(), x - robot.x());
            if (!canTurn(robot, heading, true)) return Double.POSITIVE_INFINITY;
            double length = distance + Units.metresToInches(CollectAssist.driveBeyondBall);
            for (double d = 0; ; d = Math.min(d + 2, length)) {
                Pose at = new Pose(robot.x() + d * Math.cos(heading), robot.y() + d * Math.sin(heading), heading);
                if (!isClear(at, true)) return Double.POSITIVE_INFINITY;
                if (d >= length) break;
            }
            return distance + Math.hypot(onwardX - x, onwardY - y);
        };
    }

    /** The points to drive through: a straight line if that's clear of the HIVE's legs, otherwise round them. */
    static Pose[] route(Pose from, Pose to) {
        List<Pose> points = new ArrayList<>();
        points.add(from);
        boolean narrow = PartnerPlan.isBlocked(PartnerPlan.Start.RED_WALL_MIDDLE);
        boolean passesThem = narrow && Math.min(from.y(), to.y()) < 72 && Math.max(from.y(), to.y()) > 72;
        if (passesThem || !isLineClear(from, to)) {
            double low = Math.min(from.y(), to.y()) + 1, high = Math.max(from.y(), to.y()) - 1;
            double[][] corridor = narrow ? NARROW_CORRIDOR : CORRIDOR;
            for (int i = 0; i < corridor.length; i++) {
                double[] p = corridor[from.y() < to.y() ? i : corridor.length - 1 - i];
                if (p[1] > low && p[1] < high) points.add(new Pose(p[0], p[1], to.heading()));
            }
        }
        points.add(to);
        return points.toArray(new Pose[0]);
    }

    /** Closer than this (inches), hold the pose instead of following a path to it. path() fails if they're the same but for rounding. */
    static final double SHORTEST_PATH = 0.5;

    /** The path along route(), turning steadily to the end's heading and finishing the turn a little early. */
    static Path path(Pose from, Pose to) {
        return Paths.through(route(from, to)).linear(from, to, 0.85);
    }

    /** How long route() is (inches). */
    static double routeInches(Pose from, Pose to) {
        Pose[] points = route(from, to);
        double length = 0;
        for (int i = 1; i < points.length; i++) length += points[i].distance(points[i - 1]);
        return length;
    }

    /** Whether the robot could drive straight there, whichever way it faces, with the intake stowed. */
    private static boolean isLineClear(Pose from, Pose to) {
        double radius = Math.hypot(Math.max(frontReach, backReach), halfWidth);
        int steps = (int) Math.ceil(from.distance(to) / 2) + 1;
        for (int i = 0; i <= steps; i++) {
            double x = from.x() + (to.x() - from.x()) * i / steps, y = from.y() + (to.y() - from.y()) * i / steps;
            double dx = Math.max(0, LEGS_X - x), dy = Math.max(0, Math.max(LEGS_MIN_Y - y, y - LEGS_MAX_Y));
            if (Math.hypot(dx, dy) < radius) return false;
        }
        return true;
    }

    /** Whether the robot overlaps an upright rectangle (separating axes: the field's two and the robot's two). */
    private static boolean overlaps(Pose pose, boolean deployed, double minX, double minY, double maxX, double maxY) {
        double[][] robot = corners(pose, deployed);
        double[][] box = {{minX, minY}, {maxX, minY}, {maxX, maxY}, {minX, maxY}};
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        for (double[] axis : new double[][] {{1, 0}, {0, 1}, {cos, sin}, {-sin, cos}}) {
            double[] a = span(robot, axis), b = span(box, axis);
            if (a[1] <= b[0] || b[1] <= a[0]) return false;
        }
        return true;
    }

    private static double[] span(double[][] points, double[] axis) {
        double low = Double.POSITIVE_INFINITY, high = Double.NEGATIVE_INFINITY;
        for (double[] p : points) {
            double along = p[0] * axis[0] + p[1] * axis[1];
            low = Math.min(low, along);
            high = Math.max(high, along);
        }
        return new double[] {low, high};
    }
}
