package org.firstinspires.ftc.teamcode.launch;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.helpers.Units;
import org.firstinspires.ftc.teamcode.vision.Alliance;
import org.firstinspires.ftc.teamcode.vision.HiveCells;
import org.firstinspires.ftc.teamcode.vision.HiveTarget;

import java.util.Arrays;
import java.util.EnumMap;
import java.util.Map;

/**
 * Flywheel RPM against distance for one launcher, worked out with LaunchModel when it's created, so the
 * OpMode loop only does a lookup. That takes about a second on the Control Hub, so OpModes get theirs
 * from forLauncher(), which keeps them for the next OpMode. Distances are horizontal, from the launcher's axle to
 * LimelightCamera's target point.
 */
public class RpmTable {
    public static final double MIN_DISTANCE = 0.30;
    public static final double MAX_DISTANCE = 2.30;
    public static final double STEP = 0.05;
    /** Launch speed with neither the camera's target nor odometry to go on. */
    public static final double DEFAULT_LAUNCH_SPEED_MPS = 6.0;

    private final LaunchModel.Launcher launcher;
    private final double[] rpm;
    private final double[] carrySeconds;

    private static final Map<LaunchModel.Launcher, RpmTable> KEPT = new EnumMap<>(LaunchModel.Launcher.class);
    /** The flight model settings a table was worked out with. */
    private final double[] settings = modelSettings();

    /** This launcher's table: the one from an earlier OpMode, unless the flight model's settings have changed since. */
    public static synchronized RpmTable forLauncher(LaunchModel.Launcher launcher) {
        RpmTable table = KEPT.get(launcher);
        if (table == null || !Arrays.equals(table.settings, modelSettings())) {
            table = new RpmTable(launcher);
            KEPT.put(launcher, table);
        }
        return table;
    }

    private static double[] modelSettings() {
        return new double[] {LaunchModel.dragCoefficient, LaunchModel.liftCoefficient, LaunchModel.exitSpeedRatio};
    }

    public RpmTable(LaunchModel.Launcher launcher) {
        this.launcher = launcher;
        int n = (int) Math.round((MAX_DISTANCE - MIN_DISTANCE) / STEP) + 1;
        rpm = new double[n];
        carrySeconds = new double[n];
        for (int i = 0; i < n; i++) {
            double distance = MIN_DISTANCE + i * STEP;
            rpm[i] = LaunchModel.solveRPM(launcher, distance, LaunchModel.FACE_HEIGHT);
            carrySeconds[i] = Double.isNaN(rpm[i]) ? Double.NaN
                    : LaunchModel.carrySeconds(launcher, rpm[i], distance, LaunchModel.FACE_HEIGHT);
        }
        // Distances with no scoring RPM (e.g. too close) take the nearest distance the model solved
        fillGaps(rpm);
        fillGaps(carrySeconds);
    }

    private static void fillGaps(double[] values) {
        int n = values.length;
        double[] solved = values.clone();
        for (int i = 0; i < n; i++) {
            if (!Double.isNaN(solved[i])) continue;
            for (int d = 1; d < n; d++) {
                if (i - d >= 0 && !Double.isNaN(solved[i - d])) { values[i] = solved[i - d]; break; }
                if (i + d < n && !Double.isNaN(solved[i + d])) { values[i] = solved[i + d]; break; }
            }
        }
    }

    /**
     * RPM for the field point the aim is on (HiveAim.shotPoint()), from where this launcher's axle is
     * now. Without one (null), as rpmFor(target, alliance, pose).
     *
     * @param point {x, y} in Pedro field inches, or null
     */
    public double rpmFor(double[] point, HiveTarget target, Alliance alliance, Pose pose) {
        if (point == null || pose == null) return rpmFor(target, alliance, pose);
        double[] axle = axleOnField(pose);
        return rpmAt(distanceMetres(axle, point));
    }

    /**
     * RPM for our HIVE: for the camera's target if it has one, otherwise for odometry's distance from
     * this launcher's axle to our nearest CELL (HiveCells), as HiveAim falls back to odometry for the
     * heading. A fixed default speed instead, shots before the camera saw tags went about 0.5 m/s too
     * fast and long (the sim's shot log). With no pose either (no drive), the default speed.
     *
     * @param target the camera's target this loop, or null
     * @param pose   the robot's pose (Pedro field frame), or null
     */
    public double rpmFor(HiveTarget target, Alliance alliance, Pose pose) {
        if (target != null) return rpmFor(target);
        if (pose == null) return LaunchModel.rpmForSpeed(DEFAULT_LAUNCH_SPEED_MPS);
        double[] axle = axleOnField(pose);
        return rpmAt(distanceMetres(axle, HiveCells.nearestCell(alliance, axle[0], axle[1])));
    }

    /** {x, y} of this launcher's axle on the field, in inches. */
    double[] axleOnField(Pose pose) {
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        return new double[] {
                pose.x() + Units.metresToInches(launcher.axleForward * cos - launcher.axleLeft * sin),
                pose.y() + Units.metresToInches(launcher.axleForward * sin + launcher.axleLeft * cos)};
    }

    /** Metres between two field points given in inches. */
    private static double distanceMetres(double[] a, double[] b) {
        return Units.inchesToMetres(Math.hypot(b[0] - a[0], b[1] - a[1]));
    }

    /** RPM to hit a target the camera sees, from this launcher's axle. */
    public double rpmFor(HiveTarget target) {
        return rpmAt(target.horizontalDistanceFrom(launcher.axleForward, launcher.axleLeft));
    }

    /** RPM for an axle-to-target distance, interpolated, held at the table's ends. NaN if nothing scores anywhere. */
    public double rpmAt(double distance) {
        return valueAt(rpm, distance);
    }

    /** How far the robot's velocity carries the ball in a shot from this distance (LaunchModel.carrySeconds()), as rpmAt(). */
    public double carrySecondsAt(double distance) {
        return valueAt(carrySeconds, distance);
    }

    private static double valueAt(double[] values, double distance) {
        double x = (distance - MIN_DISTANCE) / STEP;
        if (x <= 0) return values[0];
        if (x >= values.length - 1) return values[values.length - 1];
        int i = (int) Math.floor(x);
        double f = x - i;
        return values[i] * (1 - f) + values[i + 1] * f;
    }

    public double distanceAt(int i) {
        return MIN_DISTANCE + i * STEP;
    }

    public double rpmAtIndex(int i) {
        return rpm[i];
    }

    public int size() {
        return rpm.length;
    }
}
