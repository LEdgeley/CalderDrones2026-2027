package org.firstinspires.ftc.teamcode.opmodes.auto;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.launch.Shooter;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Field;

/** Test Auto carries on to its shots if its drive is blocked and never finishes. */
public class TestAutoTimeoutTest {
    private final double driveTimeoutMs = TestAuto.driveTimeoutMs;
    private final TestAuto auto = new TestAuto();

    @Before
    public void setUp() throws Exception {
        Scheduler.reset();
        TestAuto.driveTimeoutMs = 100;
        Follower follower = mock(Follower.class);
        when(follower.pose()).thenReturn(new Pose(20, 20, 0));  // short of the end of the path, for good
        field("follower").set(auto, follower);
        field("shooter").set(auto, mock(Shooter.class));
    }

    @After
    public void tearDown() {
        Scheduler.reset();
        TestAuto.driveTimeoutMs = driveTimeoutMs;
    }

    private static Field field(String name) throws Exception {
        Field field = TestAuto.class.getDeclaredField(name);
        field.setAccessible(true);
        return field;
    }

    /** Runs the auto until it aims, for up to this long, and says whether it did. */
    private boolean aimsWithin(long ms) throws Exception {
        long end = System.nanoTime() + ms * 1_000_000;
        while (System.nanoTime() < end && !field("aiming").getBoolean(auto)) {
            Scheduler.execute();
            Thread.sleep(2);
        }
        return field("aiming").getBoolean(auto);
    }

    @Test
    public void aBlockedDriveTimesOutAndTheAutoAims() throws Exception {
        Scheduler.schedule(auto.autoRoutine());
        assertFalse(aimsWithin(20));
        assertTrue(aimsWithin(2000));
    }
}
