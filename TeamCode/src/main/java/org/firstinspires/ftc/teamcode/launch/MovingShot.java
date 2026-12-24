package org.firstinspires.ftc.teamcode.launch;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.helpers.Units;

/**
 * Aiming while the robot is driving. The ball keeps the robot's velocity when it leaves, so a shot
 * aimed straight at the CELL lands off to the side the robot is moving to: from 1.6 m, about 0.4 m off
 * at 0.5 m/s. This moves the aim point back by the robot's velocity times how long the ball is carried
 * along with it (RpmTable.carrySecondsAt()), and gives the heading and each flywheel's RPM for that
 * point. With the robot still they're the same as without it.
 *
 * The heading then changes all the time as the robot drives past the HIVE. turnRate() says how fast, so
 * the drive can keep up and the aim lock can tell following it from still turning onto it.
 *
 * A shot on the move is still less likely to score from some places and in some directions (MovingOdds),
 * and it's better to stop and score than to keep moving and miss. So isReady() holds shots back unless
 * both balls have at least minChance of scoring, and while speeding up or braking (the flywheels and the
 * velocity reading lag behind) or going faster than maxSpeed. Once the robot stops they go as usual.
 *
 * Call update() every loop. Field positions are in inches and Pedro's frame, as everywhere else.
 */
@Configurable
public class MovingShot {
    /** Off: aim as if the robot were still, and let shots go at any speed. */
    public static boolean enabled = true;
    /** The least chance (0..1) of a Pollen and a Nectar both scoring for shots to go while driving. As ScoringPosition.likelyChance. */
    public static double minChance = 0.90;
    /** No shots while driving faster than this (m/s). */
    public static double maxSpeed = 0.6;
    /** The velocity must have stayed within steadyTolerance (m/s) for steadySeconds. */
    public static double steadyTolerance = 0.1;
    public static double steadySeconds = 0.2;
    /** Slower than this (m/s) counts as standing still: isReady() doesn't hold shots back. */
    public static double stillSpeed = 0.05;

    /** The aim point depends on the carry time, which depends on the aim point: this many goes settle it to a few mm. */
    private static final int ITERATIONS = 4;
    /** Closer than this (inches) the direction to the point means little, so the heading is held (as in HiveAim). */
    private static final double MIN_RANGE_INCHES = 4.0;

    private final RpmTable pollenTable;
    private final RpmTable nectarTable;

    private double heading, turnRate, pollenRpm, nectarRpm;
    private double speed;  // m/s
    private double chance;
    private boolean ready = true;

    // The velocity (inches/s) the robot has kept to, and since when
    private double steadyVx, steadyVy;
    private long steadySinceNanos;
    private boolean started = false;

    public MovingShot(RpmTable pollenTable, RpmTable nectarTable) {
        this.pollenTable = pollenTable;
        this.nectarTable = nectarTable;
    }

    /**
     * @param point        the field point {x, y} to hit (HiveAim.aimPoint())
     * @param stillHeading the heading that points at it from here (HiveAim.update())
     * @param velocity     the robot's velocity in the field frame (inches/s, rad/s)
     * @param stillChance  the chance (0..1) both balls score from here standing still (ScoringPosition)
     */
    public void update(double[] point, double stillHeading, Pose pose, Velocity velocity,
                       double stillChance) {
        update(point, stillHeading, pose, velocity, stillChance, System.nanoTime());
    }

    /** As update(), with the time given, so tests can control it. */
    void update(double[] point, double stillHeading, Pose pose, Velocity velocity, double stillChance,
                long nowNanos) {
        boolean steady = isSteady(velocity, nowNanos);
        speed = Units.inchesToMetres(Math.hypot(velocity.vx, velocity.vy));
        chance = Math.min(1.0, stillChance * oddsFactor(point, pose, velocity));
        if (!enabled) velocity = Velocity.zero();

        aimHeading(point, stillHeading, pose, velocity);
        pollenRpm = rpm(pollenTable, point, pose, velocity);
        nectarRpm = rpm(nectarTable, point, pose, velocity);
        ready = !enabled || speed < stillSpeed || (speed <= maxSpeed && steady && chance >= minChance);
    }

    /** How much the robot's movement changes the chance of scoring (MovingOdds). */
    private static double oddsFactor(double[] point, Pose pose, Velocity velocity) {
        double dx = point[0] - pose.x(), dy = point[1] - pose.y(), distance = Math.hypot(dx, dy);
        if (!(distance > 0)) return 1.0;
        double approach = (velocity.vx * dx + velocity.vy * dy) / distance;
        double right = (velocity.vx * dy - velocity.vy * dx) / distance;
        return MovingOdds.factor(Units.inchesToMetres(distance), Units.inchesToMetres(approach), Units.inchesToMetres(right));
    }

    /** The heading, along the robot's centre line. It's shared, so it uses the mean of the two balls' carry times. */
    private void aimHeading(double[] point, double stillHeading, Pose pose, Velocity velocity) {
        double dx = point[0] - pose.x(), dy = point[1] - pose.y();
        for (int i = 0; i < ITERATIONS; i++) {
            double metres = Units.inchesToMetres(Math.hypot(dx, dy));
            double carry = (pollenTable.carrySecondsAt(metres) + nectarTable.carrySecondsAt(metres)) / 2;
            dx = point[0] - velocity.vx * carry - pose.x();
            dy = point[1] - velocity.vy * carry - pose.y();
        }
        double range = Math.hypot(dx, dy);
        if (range < MIN_RANGE_INCHES || Double.isNaN(range)) {
            heading = stillHeading;
            turnRate = 0.0;
        } else {
            heading = Math.atan2(dy, dx);
            turnRate = (dy * velocity.vx - dx * velocity.vy) / (range * range);
        }
    }

    /** This launcher's RPM. */
    private static double rpm(RpmTable table, double[] point, Pose pose, Velocity velocity) {
        double[] axle = table.axleOnField(pose);
        // The axle's own velocity: the launchers are off to the sides, so turning moves them too
        double vx = velocity.vx - velocity.omega * (axle[1] - pose.y());
        double vy = velocity.vy + velocity.omega * (axle[0] - pose.x());
        double toX = point[0] - axle[0], toY = point[1] - axle[1];
        double dx = toX, dy = toY;
        for (int i = 0; i < ITERATIONS; i++) {
            double carry = table.carrySecondsAt(Units.inchesToMetres(Math.hypot(dx, dy)));
            dx = toX - vx * carry;
            dy = toY - vy * carry;
        }
        return table.rpmAt(Units.inchesToMetres(Math.hypot(dx, dy)));
    }

    private boolean isSteady(Velocity velocity, long nowNanos) {
        double change = Units.inchesToMetres(Math.hypot(velocity.vx - steadyVx, velocity.vy - steadyVy));
        if (!started || change > steadyTolerance) {
            started = true;
            steadyVx = velocity.vx;
            steadyVy = velocity.vy;
            steadySinceNanos = nowNanos;
        }
        return nowNanos - steadySinceNanos >= (long) (steadySeconds * 1e9);
    }

    /** The field heading to aim at. */
    public double heading() {
        return heading;
    }

    /** How fast that heading is changing as the robot drives (rad/s, anticlockwise). */
    public double turnRate() {
        return turnRate;
    }

    public double pollenRpm() {
        return pollenRpm;
    }

    public double nectarRpm() {
        return nectarRpm;
    }

    /** The robot's speed, in m/s. */
    public double speed() {
        return speed;
    }

    /** The chance (0..1) both balls score, driving like this. */
    public double chance() {
        return chance;
    }

    /** Whether a shot aimed this way can be relied on. */
    public boolean isReady() {
        return ready;
    }
}
