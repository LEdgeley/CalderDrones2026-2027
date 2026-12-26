package org.firstinspires.ftc.teamcode.launch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.AdditionalMatchers.aryEq;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.ArgumentMatchers.isNull;
import static org.mockito.Mockito.inOrder;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.gates.Gate;
import org.firstinspires.ftc.teamcode.gates.Gates;
import org.firstinspires.ftc.teamcode.helpers.Units;
import org.firstinspires.ftc.teamcode.vision.Alliance;
import org.firstinspires.ftc.teamcode.vision.HiveCells;
import org.firstinspires.ftc.teamcode.vision.HiveTarget;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;
import org.junit.Before;
import org.junit.Test;
import org.mockito.InOrder;

public class ShooterTest {
    private static final Pose POSE = new Pose(48, 72, 0);

    private final Flywheel pollenWheel = mock(Flywheel.class), nectarWheel = mock(Flywheel.class);
    private final RpmTable pollenTable = mock(RpmTable.class), nectarTable = mock(RpmTable.class);
    private final Gate pollenGate = mock(Gate.class), nectarGate = mock(Gate.class);
    private final Gates gates = mock(Gates.class);
    private final LimelightCamera camera = mock(LimelightCamera.class);
    private Shooter shooter;

    @Before
    public void setUp() {
        for (Flywheel wheel : new Flywheel[]{pollenWheel, nectarWheel}) {
            when(wheel.getHealth()).thenReturn(Flywheel.Health.OK);
        }
        shooter = new Shooter(new BallLauncher(pollenWheel, pollenTable, pollenGate),
                new BallLauncher(nectarWheel, nectarTable, nectarGate), gates, camera);
    }

    /** The camera sees the target 1 m in front of where the robot is now. */
    private HiveTarget seeTargetAhead(long frame) {
        HiveTarget target = new HiveTarget(HiveTarget.Cell.SCORING, 1.0, 0, 1.48, 2, 1, 0, frame, System.nanoTime() + 1_000_000_000L);
        when(camera.findTarget()).thenReturn(target);
        return target;
    }

    @Test
    public void setsTheAllianceBeforeLookingForItsTarget() {
        shooter.update(Alliance.BLUE, POSE);
        InOrder order = inOrder(camera);
        order.verify(camera).setAlliance(Alliance.BLUE);
        order.verify(camera).findTarget();
        verify(gates).update();
    }

    @Test
    public void theSpeedsAndTheHeadingGoByTheSamePoint() {
        HiveTarget target = seeTargetAhead(1);
        shooter.update(Alliance.RED, POSE);
        double[] point = {48 + Units.metresToInches(1.0), 72};
        when(pollenTable.rpmFor(aryEq(point), eq(target), eq(Alliance.RED), eq(POSE))).thenReturn(4000.0);
        when(nectarTable.rpmFor(aryEq(point), eq(target), eq(Alliance.RED), eq(POSE))).thenReturn(3500.0);
        shooter.setSpeeds(true);
        verify(pollenWheel).runToRPM(4000.0);
        verify(nectarWheel).runToRPM(3500.0);
        assertEquals(0.0, shooter.heading(), 1e-9);
        assertTrue(shooter.isLocked(0.0));
        assertFalse(shooter.isLocked(1.0));
    }

    @Test
    public void aNewAimForgetsTheOldTargetStraightAway() {
        seeTargetAhead(1);
        shooter.update(Alliance.RED, POSE);
        when(camera.findTarget()).thenReturn(null);
        shooter.update(Alliance.RED, POSE);
        assertEquals(0.0, shooter.heading(), 1e-9);
        shooter.startAiming();
        assertEquals(HiveCells.headingToNearestCell(Alliance.RED, 48, 72), shooter.heading(), 1e-9);
    }

    @Test
    public void coastingToAStopIsntStill() {
        assertTrue(Shooter.isStill(new Velocity(0, 0, 0)));
        assertTrue(Shooter.isStill(new Velocity(1, -1, 0)));
        assertFalse(Shooter.isStill(new Velocity(0, 5, 0)));
        assertFalse(Shooter.isStill(new Velocity(-5, 0, 0)));
    }

    @Test
    public void withNoOdometryItStillSetsTheSpeeds() {
        when(pollenTable.rpmFor(isNull(), isNull(), any(), isNull())).thenReturn(3000.0);
        shooter.update(Alliance.RED, null);
        shooter.startAiming();
        shooter.setSpeeds(true);
        verify(pollenWheel).runToRPM(3000.0);
        assertEquals(0.0, shooter.headingError(), 0.0);
    }

    @Test
    public void firingFeedsThatLaunchersGateOnly() {
        shooter.pollen.fire();
        verify(pollenGate).feed();
        verify(pollenWheel).shotFired();
        org.mockito.Mockito.verifyNoInteractions(nectarGate);
    }

    @Test
    public void eitherLaunchersFaultCounts() {
        assertFalse(shooter.hasFault());
        when(nectarWheel.getHealth()).thenReturn(Flywheel.Health.JAMMED);
        assertTrue(shooter.hasFault());
    }
}
