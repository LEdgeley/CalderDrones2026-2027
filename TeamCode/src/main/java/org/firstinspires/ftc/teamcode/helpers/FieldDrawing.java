package org.firstinspires.ftc.teamcode.helpers;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.bylazar.panels.Panels;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Draws the robot on the Panels Field view, so we can see where the robot thinks it is and where it
 * is trying to get to. Pedro Pathing 2 had a class like this in its tuners; Pedro Pathing 3 does not.
 *
 * What it draws:
 *  - Blue: the robot, as a circle with a line showing which way it is facing.
 *  - Green: the path it is following, and a robot outline at the end of that path. While the
 *    follower is holding a pose (aiming, collect assist, or the end of a path) the green outline is
 *    the pose it is holding.
 *  - Grey: a short trail of where the robot has been.
 *
 * How to use it: call FieldDrawing.draw(follower) once per loop, after follower.update().
 *
 * It costs almost nothing when we are not looking:
 *  - If no laptop is connected to Panels (for example at a competition, or with Panels turned off
 *    on the Driver Station), draw() returns straight away.
 *  - Otherwise it only draws when Panels is about to send the field (about 10 times a second),
 *    not every loop.
 * Each OpMode also has its own drawOnField switch to turn it off completely.
 */
public class FieldDrawing {

    /** Half the robot's width in inches, used as the radius of the robot circle. */
    public static final double ROBOT_RADIUS = 9;

    /** How many points to draw along a path. More points make a smoother curve. */
    private static final int PATH_POINTS = 20;

    /** How many recent poses the grey trail remembers (about 5 seconds at 10 draws a second). */
    private static final int TRAIL_LENGTH = 50;

    // Style is (fill colour, outline colour, outline width). Lines use the outline colour.
    private static final Style ROBOT_STYLE = new Style("transparent", "#2196F3", 1.0);
    private static final Style TARGET_STYLE = new Style("transparent", "#4CAF50", 1.0);
    private static final Style TRAIL_STYLE = new Style("transparent", "#9E9E9E", 0.5);

    // The trail is a ring buffer: trailNext is where the next pose goes, trailCount how many are used
    private static final double[] trailX = new double[TRAIL_LENGTH];
    private static final double[] trailY = new double[TRAIL_LENGTH];
    private static int trailNext = 0;
    private static int trailCount = 0;

    // The follower we drew last time. A different one means a new OpMode, so the trail starts again.
    private static Follower lastFollower = null;

    // The points along the last path we drew, worked out once per path instead of every draw
    private static Path lastPath = null;
    private static final double[] pathX = new double[PATH_POINTS + 1];
    private static final double[] pathY = new double[PATH_POINTS + 1];

    private FieldDrawing() {
    }

    /**
     * True when a laptop is connected to Panels. When Panels is turned off on the Driver Station
     * nothing can connect, so this is false then too.
     */
    public static boolean isPanelsConnected() {
        return Panels.INSTANCE.getClientsCount() > 0;
    }

    /** Draw the robot, its path and its target. Call once per loop, after follower.update(). */
    public static void draw(Follower follower) {
        if (follower == null || !isPanelsConnected()) return;

        if (follower != lastFollower) {
            clearTrail();
            lastPath = null;
            lastFollower = follower;
        }

        FieldManager field = PanelsField.INSTANCE.getField();
        // Panels only sends the field about 10 times a second; don't draw on the loops in between
        if (!field.getShouldUpdateCanvas()) return;

        // Use Pedro's field coordinates (inches, origin in a corner)
        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());

        Pose pose = follower.pose();
        addToTrail(pose);
        drawTrail(field);

        Path path = follower.currentPath();
        if (path != null) {
            drawPath(field, path);
            drawRobot(field, path.endPose(), TARGET_STYLE);
        } else if (follower.mode() == Follower.Mode.HOLD) {
            // With no path, poseAt() gives the pose being held (the number is ignored)
            drawRobot(field, follower.poseAt(1.0), TARGET_STYLE);
        }

        drawRobot(field, pose, ROBOT_STYLE);

        field.update();
    }

    /** A circle for the robot and a line from its centre showing which way it faces. */
    private static void drawRobot(FieldManager field, Pose pose, Style style) {
        if (pose == null || Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading())) {
            return;
        }
        field.setStyle(style);
        field.moveCursor(pose.x(), pose.y());
        field.circle(ROBOT_RADIUS);

        double frontX = pose.x() + ROBOT_RADIUS * Math.cos(pose.heading());
        double frontY = pose.y() + ROBOT_RADIUS * Math.sin(pose.heading());
        field.moveCursor(pose.x(), pose.y());
        field.line(frontX, frontY);
    }

    /** The path as short straight lines between points along it. */
    private static void drawPath(FieldManager field, Path path) {
        if (path != lastPath) {
            // A new path: work out its points once
            for (int i = 0; i <= PATH_POINTS; i++) {
                Pose point = path.get((double) i / PATH_POINTS);
                pathX[i] = point.x();
                pathY[i] = point.y();
            }
            lastPath = path;
        }

        field.setStyle(TARGET_STYLE);
        for (int i = 0; i < PATH_POINTS; i++) {
            field.moveCursor(pathX[i], pathY[i]);
            field.line(pathX[i + 1], pathY[i + 1]);
        }
    }

    private static void addToTrail(Pose pose) {
        if (Double.isNaN(pose.x()) || Double.isNaN(pose.y())) return;
        trailX[trailNext] = pose.x();
        trailY[trailNext] = pose.y();
        trailNext = (trailNext + 1) % TRAIL_LENGTH;
        if (trailCount < TRAIL_LENGTH) trailCount++;
    }

    /** Lines joining the remembered poses, oldest to newest. */
    private static void drawTrail(FieldManager field) {
        field.setStyle(TRAIL_STYLE);
        int oldest = (trailNext - trailCount + TRAIL_LENGTH) % TRAIL_LENGTH;
        for (int i = 0; i < trailCount - 1; i++) {
            int from = (oldest + i) % TRAIL_LENGTH;
            int to = (from + 1) % TRAIL_LENGTH;
            field.moveCursor(trailX[from], trailY[from]);
            field.line(trailX[to], trailY[to]);
        }
    }

    /** Forget the trail. draw() does this itself when a new OpMode starts. */
    public static void clearTrail() {
        trailNext = 0;
        trailCount = 0;
    }
}
