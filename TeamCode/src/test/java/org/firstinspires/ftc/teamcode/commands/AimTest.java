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
import org.firstinspires.ftc.teamcode.launch.MovingShot;
import org.firstinspires.ftc.teamcode.vision.HiveAim;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** When auto-aim counts as locked, which launches wait for. The robot is still and on target unless a test says otherwise. */
public class AimTest {
    private HiveAim hiveAim;
    private boolean odometryAllowed = false;
    private MovingShot shot;
    private Follower follower;
    private DriveCommands.Aim aim;

    @Before
    public void setUp() {
        Scheduler.reset();
        follower = mock(Follower.class);
        when(follower.pose()).thenReturn(new Pose(48, 72, 0));
        when(follower.twist()).thenReturn(new Twist(0, 0, 0));
        hiveAim = mock(HiveAim.class);
        shot = mock(MovingShot.class);
        when(shot.isReady()).thenReturn(true);
        aim = new DriveCommands.Aim(mock(TeleOpDrive.class), mock(DriveMixer.class), follower, hiveAim,
                shot, () -> odometryAllowed, mock(LimelightCamera.class), end -> { });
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
        when(shot.heading()).thenReturn(Math.toRadians(20));
        Scheduler.execute();
        assertFalse(aim.isLocked());
    }

    @Test
    public void turningWithAMovingAimIsSettledAndTurningAgainstItIsNot() {
        when(hiveAim.isFromVision()).thenReturn(true);
        when(shot.turnRate()).thenReturn(0.5);
        when(follower.twist()).thenReturn(new Twist(0, 0, 0.5));
        Scheduler.execute();
        assertTrue(aim.isLocked());
        when(follower.twist()).thenReturn(new Twist(0, 0, 0));
        Scheduler.execute();
        assertFalse(aim.isLocked());
    }

    @Test
    public void doesNotLockWhileDrivingTooFastForAShot() {
        when(hiveAim.isFromVision()).thenReturn(true);
        when(shot.isReady()).thenReturn(false);
        Scheduler.execute();
        assertFalse(aim.isLocked());
    }
}
