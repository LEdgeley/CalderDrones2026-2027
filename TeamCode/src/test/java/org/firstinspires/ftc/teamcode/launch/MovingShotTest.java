package org.firstinspires.ftc.teamcode.launch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.helpers.Units;
import org.junit.After;
import org.junit.Before;
import org.junit.BeforeClass;
import org.junit.Test;

/**
 * Aiming while driving. The shots are flown in three dimensions here, separately from LaunchModel's
 * two, with the robot's velocity added as the ball leaves.
 */
public class MovingShotTest {
    private static final long MS = 1_000_000L;
    private static final double[] POINT = {60, 54};
    private static final LaunchModel.Launcher[] LAUNCHERS = LaunchModel.Launcher.values();

    private static RpmTable pollen;
    private static RpmTable nectar;

    private final boolean enabled = MovingShot.enabled;
    private MovingShot shot;

    @BeforeClass
    public static void buildTables() {
        pollen = new RpmTable(LaunchModel.Launcher.POLLEN);
        nectar = new RpmTable(LaunchModel.Launcher.NECTAR);
    }

    @Before
    public void setUp() {
        shot = new MovingShot(pollen, nectar);
    }

    @After
    public void restore() {
        MovingShot.enabled = enabled;
    }

    /** The robot this far (m) from the point, on its audience side, turned to heading. */
    private static Pose poseAt(double metres, double heading) {
        return new Pose(POINT[0], POINT[1] - Units.metresToInches(metres), heading);
    }

    /** A field velocity in m/s and rad/s. */
    private static Velocity velocity(double x, double y, double omega) {
        return new Velocity(Units.metresToInches(x), Units.metresToInches(y), omega);
    }

    /** Updates with the robot turned to the heading it asks for and turning with it, as the drive holds it. */
    private Pose aim(double metres, double vx, double vy, long nowNanos) {
        Pose pose = poseAt(metres, Math.PI / 2);
        shot.update(POINT, Math.PI / 2, pose, velocity(vx, vy, 0), nowNanos);
        pose = poseAt(metres, shot.heading());
        shot.update(POINT, Math.PI / 2, pose, velocity(vx, vy, shot.turnRate()), nowNanos);
        return pose;
    }

    private double rpm(LaunchModel.Launcher launcher) {
        return launcher == LaunchModel.Launcher.POLLEN ? shot.pollenRpm() : shot.nectarRpm();
    }

    /** Where (field x, y in metres) the ball comes down through the CELL face's height. */
    private static double[] land(LaunchModel.Launcher l, double rpm, Pose pose, Velocity v) {
        double radius = l.ballDiameter / 2, area = Math.PI * radius * radius;
        double drag = 0.5 * 1.225 * LaunchModel.dragCoefficient * area / l.ballMass;
        double lift = 0.5 * 1.225 * LaunchModel.liftCoefficient * area / l.ballMass;
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        double angle = Math.toRadians(l.angleDeg), reach = LaunchModel.FLYWHEEL_DIAMETER / 2 + radius;
        double forward = l.axleForward + reach * Math.sin(angle) + l.runout * Math.cos(angle);
        double x = Units.inchesToMetres(pose.x()) + forward * cos - l.axleLeft * sin;
        double y = Units.inchesToMetres(pose.y()) + forward * sin + l.axleLeft * cos;
        double z = l.axleHeight - reach * Math.cos(angle) + l.runout * Math.sin(angle);
        double exit = LaunchModel.exitSpeed(rpm);
        double axleX = l.axleForward * cos - l.axleLeft * sin, axleY = l.axleForward * sin + l.axleLeft * cos;
        double vx = exit * Math.cos(angle) * cos + Units.inchesToMetres(v.vx) - v.omega * axleY;
        double vy = exit * Math.cos(angle) * sin + Units.inchesToMetres(v.vy) + v.omega * axleX;
        double vz = exit * Math.sin(angle);
        double dt = 0.001;
        for (int i = 0; i < 3000; i++) {
            double speed = Math.sqrt(vx * vx + vy * vy + vz * vz);
            double along = vx * cos + vy * sin;  // topspin lifts square to the motion, in the launcher's plane
            double ax = -drag * speed * vx + lift * speed * vz * cos;
            double ay = -drag * speed * vy + lift * speed * vz * sin;
            double az = -9.81 - drag * speed * vz - lift * speed * along;
            vx += ax * dt;
            vy += ay * dt;
            vz += az * dt;
            x += vx * dt;
            y += vy * dt;
            z += vz * dt;
            if (vz < 0 && z <= LaunchModel.FACE_HEIGHT) return new double[] {x, y};
        }
        throw new AssertionError("never came down");
    }

    private static double apart(double[] a, double[] b) {
        return Math.hypot(a[0] - b[0], a[1] - b[1]);
    }

    @Test
    public void standingStillItChangesNothing() {
        Pose pose = aim(1.4, 0, 0, 0);
        assertEquals(Math.PI / 2, shot.heading(), 1e-9);
        assertEquals(0.0, shot.turnRate(), 1e-9);
        assertEquals(pollen.rpmFor(POINT, null, null, pose), shot.pollenRpm(), 1e-6);
        assertEquals(nectar.rpmFor(POINT, null, null, pose), shot.nectarRpm(), 1e-6);
        assertTrue(shot.isReady());
    }

    @Test
    public void shotsWhileDrivingLandWhereTheyWouldStandingStill() {
        double worst = 0, worstWithout = 0;
        for (double metres : new double[] {1.2, 1.4, 1.6, 1.8}) {
            Pose still = aim(metres, 0, 0, 0);
            double[][] want = new double[2][];
            double[] stillRpm = new double[2];
            for (LaunchModel.Launcher l : LAUNCHERS) {
                stillRpm[l.ordinal()] = rpm(l);
                want[l.ordinal()] = land(l, rpm(l), still, velocity(0, 0, 0));
            }
            for (int direction = 0; direction < 360; direction += 45) {
                double vx = 0.4 * Math.cos(Math.toRadians(direction)), vy = 0.4 * Math.sin(Math.toRadians(direction));
                Pose pose = aim(metres, vx, vy, 0);
                for (LaunchModel.Launcher l : LAUNCHERS) {
                    double[] target = want[l.ordinal()];
                    worst = Math.max(worst, apart(target, land(l, rpm(l), pose, velocity(vx, vy, shot.turnRate()))));
                    worstWithout = Math.max(worstWithout,
                            apart(target, land(l, stillRpm[l.ordinal()], still, velocity(vx, vy, 0))));
                }
            }
        }
        assertTrue("landed " + worst + " m out", worst < 0.06);
        assertTrue("without it, only " + worstWithout + " m out", worstWithout > 0.3);
    }

    @Test
    public void drivingAtTheHiveScoresOnlyWithTheAllowance() {
        for (double speed : new double[] {-0.4, 0.4}) {
            double still = pollen.rpmAt(1.6);
            aim(1.6, 0, speed, 0);
            double distance = Math.hypot(1.6 - LaunchModel.Launcher.POLLEN.axleForward, LaunchModel.Launcher.POLLEN.axleLeft);
            assertTrue(pollen.scores(shot.pollenRpm(), distance, speed));
            assertFalse(pollen.scores(still, distance, speed));
        }
    }

    @Test
    public void theTurnRateIsHowFastTheHeadingChanges() {
        double vx = 0.5, vy = -0.2, dt = 0.01;
        Pose now = poseAt(1.4, Math.PI / 2);
        Pose later = new Pose(now.x() + Units.metresToInches(vx * dt), now.y() + Units.metresToInches(vy * dt), now.heading());
        shot.update(POINT, 0, now, velocity(vx, vy, 0), 0);
        double before = shot.heading(), rate = shot.turnRate();
        shot.update(POINT, 0, later, velocity(vx, vy, 0), 0);
        assertTrue(Math.abs(rate) > 0.2);
        assertEquals((shot.heading() - before) / dt, rate, 0.03);
    }

    @Test
    public void aSteadySpeedIsReadyAndAChangingOneIsNot() {
        aim(1.4, 0.4, 0, 0);
        assertFalse(shot.isReady());
        aim(1.4, 0.42, 0, 250 * MS);
        assertTrue(shot.isReady());
        aim(1.4, 0.2, 0, 270 * MS);  // braking
        assertFalse(shot.isReady());
        aim(1.4, 0.2, 0, 480 * MS);
        assertTrue(shot.isReady());
    }

    @Test
    public void tooFastIsNotReadyHoweverSteady() {
        aim(1.4, MovingShot.maxSpeed + 0.05, 0, 0);
        aim(1.4, MovingShot.maxSpeed + 0.05, 0, 1000 * MS);
        assertFalse(shot.isReady());
    }

    @Test
    public void notReadyWhereNoShotScores() {
        // Backing away at the far end of the tables: the RPM can't be raised any further
        aim(2.25, 0, -0.55, 0);
        aim(2.25, 0, -0.55, 1000 * MS);
        assertFalse(shot.isReady());
    }

    @Test
    public void switchedOffItAimsAsIfStillAndNeverHoldsAShotBack() {
        aim(1.4, 0, 0, 0);
        double stillRpm = shot.pollenRpm();
        MovingShot.enabled = false;
        aim(1.4, 1.2, 0, 0);
        assertEquals(Math.PI / 2, shot.heading(), 1e-9);
        assertEquals(0.0, shot.turnRate(), 1e-9);
        assertEquals(stillRpm, shot.pollenRpm(), 1e-6);
        assertTrue(shot.isReady());
    }
}
