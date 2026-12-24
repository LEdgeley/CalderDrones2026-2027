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
 * Aiming while driving. The shots are flown by ShotSimulator, separately from LaunchModel.
 */
public class MovingShotTest {
    private static final long MS = 1_000_000L;
    private static final double[] POINT = {60, 54};
    private static final LaunchModel.Launcher[] LAUNCHERS = LaunchModel.Launcher.values();

    private static RpmTable pollen;
    private static RpmTable nectar;

    private final boolean enabled = MovingShot.enabled;
    private MovingShot shot;
    private double stillChance = 1.0;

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
        shot.update(POINT, Math.PI / 2, pose, velocity(vx, vy, 0), stillChance, nowNanos);
        pose = poseAt(metres, shot.heading());
        shot.update(POINT, Math.PI / 2, pose, velocity(vx, vy, shot.turnRate()), stillChance, nowNanos);
        return pose;
    }

    private double rpm(LaunchModel.Launcher launcher) {
        return launcher == LaunchModel.Launcher.POLLEN ? shot.pollenRpm() : shot.nectarRpm();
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
                want[l.ordinal()] = ShotSimulator.land(l, rpm(l), still, velocity(0, 0, 0));
            }
            for (int direction = 0; direction < 360; direction += 45) {
                double vx = 0.4 * Math.cos(Math.toRadians(direction)), vy = 0.4 * Math.sin(Math.toRadians(direction));
                Pose pose = aim(metres, vx, vy, 0);
                for (LaunchModel.Launcher l : LAUNCHERS) {
                    double[] target = want[l.ordinal()];
                    worst = Math.max(worst, apart(target, ShotSimulator.land(l, rpm(l), pose, velocity(vx, vy, shot.turnRate()))));
                    worstWithout = Math.max(worstWithout,
                            apart(target, ShotSimulator.land(l, stillRpm[l.ordinal()], still, velocity(vx, vy, 0))));
                }
            }
        }
        assertTrue("landed " + worst + " m out", worst < 0.06);
        assertTrue("without it, only " + worstWithout + " m out", worstWithout > 0.3);
    }

    @Test
    public void theTurnRateIsHowFastTheHeadingChanges() {
        double vx = 0.5, vy = -0.2, dt = 0.01;
        Pose now = poseAt(1.4, Math.PI / 2);
        Pose later = new Pose(now.x() + Units.metresToInches(vx * dt), now.y() + Units.metresToInches(vy * dt), now.heading());
        shot.update(POINT, 0, now, velocity(vx, vy, 0), 1, 0);
        double before = shot.heading(), rate = shot.turnRate();
        shot.update(POINT, 0, later, velocity(vx, vy, 0), 1, 0);
        assertTrue(Math.abs(rate) > 0.2);
        assertEquals((shot.heading() - before) / dt, rate, 0.03);
    }

    @Test
    public void aSteadySpeedIsReadyAndAChangingOneIsNot() {
        aim(1.0, 0.3, 0, 0);
        assertFalse(shot.isReady());
        aim(1.0, 0.32, 0, 250 * MS);
        assertTrue(shot.isReady());
        aim(1.0, 0.1, 0, 270 * MS);  // braking
        assertFalse(shot.isReady());
        aim(1.0, 0.1, 0, 480 * MS);
        assertTrue(shot.isReady());
    }

    @Test
    public void tooFastIsNotReadyHoweverSteady() {
        assertTrue(isReadyDriving(0, MovingShot.maxSpeed - 0.05));
        assertFalse(isReadyDriving(0, MovingShot.maxSpeed + 0.05));
    }

    /** Drives like this, 1.2 m away, until it's steady. */
    private boolean isReadyDriving(double vx, double vy) {
        aim(1.2, vx, vy, 0);
        aim(1.2, vx, vy, 1000 * MS);
        return shot.isReady();
    }

    @Test
    public void aMovingShotWaitsForAGoodEnoughChance() {
        stillChance = 0.95;
        assertTrue(isReadyDriving(0, 0.4));  // at the CELL
        assertFalse(isReadyDriving(0, -0.4));  // backing away
        assertTrue(shot.chance() < 0.7);
        stillChance = 0.5;
        assertFalse(isReadyDriving(0.1, 0));
    }

    @Test
    public void onceStoppedAShotGoesWhateverItsChance() {
        stillChance = 0.5;
        assertTrue(isReadyDriving(0, 0));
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
