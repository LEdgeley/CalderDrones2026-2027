package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.pedropathing.ivy.Scheduler;

import org.firstinspires.ftc.teamcode.flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.gates.Gate;
import org.firstinspires.ftc.teamcode.launch.BallLauncher;
import org.firstinspires.ftc.teamcode.launch.RpmTable;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** What launches do while the CELL isn't confirmed up. Everything else is ready. */
public class LaunchTest {
    private final Gate gate = mock(Gate.class);
    private HiveTracker.Status cell = HiveTracker.Status.UP;
    private boolean aimReady = true, held = true;
    private String dropped;
    private LaunchCommands.Launch launch;
    private LaunchCommands.FireAll fireAll;

    @Before
    public void setUp() {
        Scheduler.reset();
        Flywheel wheel = mock(Flywheel.class);
        when(wheel.isReady()).thenReturn(true);
        when(wheel.getHealth()).thenReturn(Flywheel.Health.OK);
        BallLauncher launcher = new BallLauncher(wheel, mock(RpmTable.class), gate);
        ShotReadiness readiness = mock(ShotReadiness.class);
        when(readiness.isReady()).thenReturn(true);
        LaunchCommands.Conditions conditions = new LaunchCommands.Conditions(mock(LimelightCamera.class), readiness,
                () -> false, () -> aimReady, () -> cell);
        launch = new LaunchCommands.Launch(launcher, conditions, end -> { }, why -> dropped = why);
        fireAll = new LaunchCommands.FireAll(conditions, () -> held, launcher);
    }

    @After
    public void tearDown() {
        Scheduler.reset();
    }

    private void at(double seconds) {
        launch.execute((long) (seconds * 1e9));
    }

    @Test
    public void firesStraightAwayAtACellThatIsUp() {
        launch.start();
        at(0);
        verify(gate).feed();
        assertNull(dropped);
    }

    @Test
    public void waitsWhileUnsureThenFiresOnceTheCellIsConfirmed() {
        cell = HiveTracker.Status.UNSURE;
        launch.start();
        at(0);
        at(2.9);
        verify(gate, never()).feed();
        assertFalse(launch.done());
        cell = HiveTracker.Status.UP;
        at(2.95);
        verify(gate).feed();
        assertNull(dropped);
    }

    @Test
    public void isDroppedAfterThreeSecondsUnsure() {
        cell = HiveTracker.Status.UNSURE;
        launch.start();
        at(0);
        at(3.1);
        assertTrue(launch.done());
        assertTrue(dropped.contains("can't see"));
        cell = HiveTracker.Status.UP;
        at(3.2);
        verify(gate, never()).feed();
    }

    @Test
    public void theThreeSecondsOnlyCountWithTheAimReady() {
        cell = HiveTracker.Status.UNSURE;
        aimReady = false;
        launch.start();
        at(0);
        at(10);
        aimReady = true;
        at(11);
        at(13.9);
        assertNull(dropped);
        at(14.1);
        assertTrue(launch.done());
    }

    @Test
    public void isDroppedAtOnceWhenTheCameraSeesATip() {
        cell = HiveTracker.Status.DOWN;
        launch.start();
        at(0);
        assertTrue(launch.done());
        assertTrue(dropped.contains("tipping"));
        verify(gate, never()).feed();
    }

    @Test
    public void canBeQueuedAgainAfterBeingDropped() {
        cell = HiveTracker.Status.DOWN;
        Scheduler.schedule(launch);
        Scheduler.execute();
        Scheduler.execute();
        assertFalse(launch.isScheduled());
        cell = HiveTracker.Status.UP;
        Scheduler.schedule(launch);
        Scheduler.execute();
        verify(gate).feed();
    }

    @Test
    public void feedsEachBallAskedForOnceTheGateHasHadTimeToClose() {
        launch.start();
        at(0);
        assertTrue(launch.addBall());
        at(0.1);
        at(0.34);
        verify(gate, times(1)).feed();
        assertFalse(launch.done());
        at(0.36);
        verify(gate, times(2)).feed();
        assertTrue(launch.done());
        at(1);
        verify(gate, times(2)).feed();
    }

    @Test
    public void doesNotFeedIntoAnOpenGate() {
        when(gate.isOpen()).thenReturn(true);
        launch.start();
        at(0);
        verify(gate, never()).feed();
        when(gate.isOpen()).thenReturn(false);
        at(0.1);
        verify(gate).feed();
    }

    @Test
    public void aNewLaunchStillWaitsForTheGateAfterTheLastOne() {
        launch.start();
        at(0);
        launch.start();
        at(0.3);
        verify(gate, times(1)).feed();
        at(0.36);
        verify(gate, times(2)).feed();
    }

    @Test
    public void onlySoManyBallsCanWait() {
        launch.start();
        for (int i = 1; i < LaunchCommands.maxWaiting; i++) assertTrue(launch.addBall());
        assertFalse(launch.addBall());
    }

    @Test
    public void aTipDropsEveryBallWaiting() {
        launch.start();
        launch.addBall();
        at(0);
        cell = HiveTracker.Status.DOWN;
        at(1);
        assertTrue(launch.done());
        assertTrue(dropped.contains("tipping"));
        verify(gate, times(1)).feed();
    }

    @Test
    public void fireAllPausesUntilACellIsUp() {
        cell = HiveTracker.Status.DOWN;
        Scheduler.schedule(fireAll);
        for (int i = 0; i < 5; i++) Scheduler.execute();
        assertEquals(0, fireAll.feeds());
        assertTrue(fireAll.isScheduled());
        cell = HiveTracker.Status.UP;
        Scheduler.execute();
        assertEquals(1, fireAll.feeds());
    }
}
