package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;

import org.firstinspires.ftc.teamcode.drive.TeleOpDrive;
import org.firstinspires.ftc.teamcode.vision.HiveAim;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** When auto-aim counts as locked, which launches wait for. The robot is always still and on target here. */
public class AimTest {
    private HiveAim hiveAim;
    private boolean odometryAllowed = false;
    private double aimHeading = 0.0;
    private DriveCommands.Aim aim;

    @Before
    public void setUp() {
        Scheduler.reset();
        Follower follower = mock(Follower.class);
        when(follower.pose()).thenReturn(new Pose(48, 72, 0));
        when(follower.twist()).thenReturn(new Twist(0, 0, 0));
        hiveAim = mock(HiveAim.class);
        aim = new DriveCommands.Aim(mock(TeleOpDrive.class), mock(DriveMixer.class), follower, hiveAim,
                () -> aimHeading, () -> odometryAllowed, mock(LimelightCamera.class), end -> { });
        Scheduler.schedule(aim);
    }

    @After
    public void tearDown() {
        Scheduler.reset();
    }

    @Test
    public void locksOnTheCamerasHeading() {
        when(hiveAim.isFromVision()).thenReturn(true);
        Scheduler.execute();
        assertTrue(aim.isLocked());
    }

    @Test
    public void waitsForTheCameraWhileItMayStillSeeTags() {
        Scheduler.execute();
        assertFalse(aim.isLocked());
    }

    @Test
    public void locksOnOdometryOnceTheCameraHasHadItsChance() {
        Scheduler.execute();
        assertFalse(aim.isLocked());
        odometryAllowed = true;
        Scheduler.execute();
        assertTrue(aim.isLocked());
    }

    @Test
    public void odometryStillHasToBeOnTarget() {
        odometryAllowed = true;
        aimHeading = Math.toRadians(20);
        Scheduler.execute();
        assertFalse(aim.isLocked());
    }
}
