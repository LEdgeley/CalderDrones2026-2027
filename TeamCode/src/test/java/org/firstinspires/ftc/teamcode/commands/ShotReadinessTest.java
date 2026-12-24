package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import org.firstinspires.ftc.teamcode.vision.HiveTarget;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;
import org.junit.Before;
import org.junit.Test;

/** When the flywheels' distance is worth shooting on, and whether it's the camera's or odometry's. */
public class ShotReadinessTest {
    private static final long MS = 1_000_000L;

    private final ShotReadiness readiness = new ShotReadiness();
    private LimelightCamera camera;

    @Before
    public void setUp() {
        camera = mock(LimelightCamera.class);
        when(camera.isAvailable()).thenReturn(true);
        when(camera.getMode()).thenReturn(LimelightCamera.Mode.TAGS);
        when(camera.isSettled()).thenReturn(true);
    }

    private void update(long ms, boolean tagsInView) {
        HiveTarget target = tagsInView
                ? new HiveTarget(HiveTarget.Cell.SCORING, 1, 0, 1.48, 2, 1, 0, ms, ms * MS) : null;
        readiness.update(camera, target, ms * MS);
    }

    @Test
    public void tagsInViewAreReadyStraightAway() {
        update(0, false);
        assertFalse(readiness.isReady());
        update(20, true);
        assertTrue(readiness.isReady());
        assertTrue(readiness.fromTags());
        assertFalse(readiness.hasGivenUpOnTags());
    }

    @Test
    public void withNoTagsItWaitsThenUsesOdometry() {
        update(0, false);
        update(740, false);
        assertFalse(readiness.isReady());
        update(760, false);
        assertTrue(readiness.isReady());
        assertFalse(readiness.fromTags());
        assertTrue(readiness.hasGivenUpOnTags());
    }

    @Test
    public void tagsLostAfterBeingSeenAreWaitedForAgain() {
        update(0, false);
        update(5000, true);
        update(5400, false);
        assertFalse(readiness.isReady());
        assertFalse(readiness.fromTags());
        update(5760, false);
        assertTrue(readiness.isReady());
        assertFalse(readiness.fromTags());
        assertTrue(readiness.hasGivenUpOnTags());
    }

    @Test
    public void aShortDropoutStillCountsAsInView() {
        update(0, false);
        update(100, true);
        update(300, false);
        assertTrue(readiness.isReady());
        assertTrue(readiness.fromTags());
    }

    @Test
    public void tagsSeenAgainAreUsedAgain() {
        update(0, false);
        update(1000, false);
        assertTrue(readiness.hasGivenUpOnTags());
        update(1020, true);
        assertTrue(readiness.fromTags());
        assertFalse(readiness.hasGivenUpOnTags());
    }

    @Test
    public void aMissingCameraGoesToOdometryAfterTheWait() {
        when(camera.isAvailable()).thenReturn(false);
        update(0, false);
        assertFalse(readiness.isReady());
        update(760, false);
        assertTrue(readiness.hasGivenUpOnTags());
    }

    @Test
    public void movingTheCameraStartsTheWaitAgain() {
        update(0, false);
        update(100, true);
        when(camera.getMode()).thenReturn(LimelightCamera.Mode.FLOOR);
        update(120, false);
        assertFalse(readiness.isReady());
        when(camera.getMode()).thenReturn(LimelightCamera.Mode.TAGS);
        update(200, false);
        update(900, false);
        assertFalse(readiness.isReady());
        update(960, false);
        assertTrue(readiness.isReady());
    }

    @Test
    public void anImageFromBeforeTheCameraSettledDoesNotCount() {
        update(100, false);
        HiveTarget early = new HiveTarget(HiveTarget.Cell.SCORING, 1, 0, 1.48, 2, 1, 0, 1, 50 * MS);
        readiness.update(camera, early, 120 * MS);
        assertFalse(readiness.isReady());
    }
}
