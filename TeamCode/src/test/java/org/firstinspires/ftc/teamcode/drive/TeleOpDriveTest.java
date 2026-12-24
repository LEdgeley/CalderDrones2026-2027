package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.vision.Alliance;
import org.junit.After;
import org.junit.Test;

/** Which heading lock TeleOpDrive uses, which way field-centric forward is, and what ends auto-aim. */
public class TeleOpDriveTest {
    // The values before each test, put back afterwards so other tests (ConstantsTest) see the real ones
    private final boolean foresightTuned = Constants.foresightTuned;
    private final boolean useForesight = TeleOpDrive.useForesight;

    @After
    public void restore() {
        Constants.foresightTuned = foresightTuned;
        TeleOpDrive.useForesight = useForesight;
    }

    @Test
    public void foresightIsUsedOnceItIsMarkedTuned() {
        Constants.foresightTuned = true;  // as the sim's sim-overrides.txt sets it
        TeleOpDrive.useForesight = true;
        assertTrue(new TeleOpDrive(mock(Follower.class)).usingForesight());
    }

    @Test
    public void foresightIsNotUsedWhileUntuned() {
        Constants.foresightTuned = false;
        TeleOpDrive.useForesight = true;
        assertFalse(new TeleOpDrive(mock(Follower.class)).usingForesight());
    }

    @Test
    public void foresightStaysOffWhenSwitchedOffEvenIfTuned() {
        Constants.foresightTuned = true;
        TeleOpDrive.useForesight = false;
        assertFalse(new TeleOpDrive(mock(Follower.class)).usingForesight());
    }

    /** The drive power for the left stick pushed away from the driver, with the robot at this heading. */
    private static DrivePowers pushedAway(Alliance alliance, double heading) {
        Follower follower = mock(Follower.class);
        when(follower.pose()).thenReturn(new Pose(72, 72, heading));
        when(follower.twist()).thenReturn(Twist.zero());
        TeleOpDrive drive = new TeleOpDrive(follower);
        drive.setAlliance(alliance);
        Gamepad gamepad = mock(Gamepad.class);
        when(gamepad.circleWasPressed()).thenReturn(true);  // to field-centric
        gamepad.left_stick_y = -1;
        drive.readDriver(gamepad);
        return drive.translation();
    }

    @Test
    public void fieldCentricForwardIsAwayFromTheAlliancesOwnWall() {
        assertEquals(TeleOpDrive.normalSpeed, pushedAway(Alliance.RED, 0).forward(), 1e-9);
        assertEquals(-TeleOpDrive.normalSpeed, pushedAway(Alliance.RED, Math.PI).forward(), 1e-9);
        assertEquals(TeleOpDrive.normalSpeed, pushedAway(Alliance.BLUE, Math.PI).forward(), 1e-9);
        assertEquals(-TeleOpDrive.normalSpeed, pushedAway(Alliance.BLUE, 0).forward(), 1e-9);
    }

    @Test
    public void onlyAFirmTurnEndsAutoAim() {
        Follower follower = mock(Follower.class);
        when(follower.pose()).thenReturn(new Pose(72, 72, 0));
        when(follower.twist()).thenReturn(Twist.zero());
        when(follower.velocity()).thenReturn(Velocity.zero());
        TeleOpDrive drive = new TeleOpDrive(follower);
        drive.startAiming();
        Gamepad gamepad = mock(Gamepad.class);
        gamepad.right_stick_x = 0.1f;
        drive.update(gamepad, () -> 0);
        assertTrue(drive.isAiming());
        gamepad.right_stick_x = 0.5f;
        drive.update(gamepad, () -> 0);
        assertFalse(drive.isAiming());
    }
}
