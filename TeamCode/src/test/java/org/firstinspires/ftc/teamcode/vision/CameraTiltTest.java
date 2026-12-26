package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** When the camera's mount swings to the shooting pitch: in an auto's INIT, but not until START in a TeleOp. */
public class CameraTiltTest {
    private final long settleMs = LimelightConstants.tiltSettleMs;
    private final Servo tilt = mock(Servo.class);
    private final HardwareMap map = mock(HardwareMap.class);

    @Before
    public void setUp() {
        LimelightConstants.tiltSettleMs = 0;
        when(map.get(Servo.class, LimelightConstants.tiltServoName)).thenReturn(tilt);
    }

    @After
    public void restoreSettings() {
        LimelightConstants.tiltSettleMs = settleMs;
    }

    @Test
    public void anAutosSwingsInInit() {
        LimelightCamera camera = new LimelightCamera(map, Alliance.RED);
        verify(tilt).setPosition(LimelightConstants.shootingServoPosition);
        camera.start();
        verify(tilt, times(1)).setPosition(anyDouble());
        assertTrue(camera.isSettled());
    }

    @Test
    public void aTeleOpsWaitsForStart() {
        LimelightCamera camera = LimelightCamera.forTeleOp(map, Alliance.RED);
        verify(tilt, never()).setPosition(anyDouble());
        assertFalse(camera.isSettled());

        camera.start();
        verify(tilt).setPosition(LimelightConstants.shootingServoPosition);
        assertTrue(camera.isSettled());
    }
}
