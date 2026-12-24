package org.firstinspires.ftc.teamcode.helpers;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.junit.Before;
import org.junit.Test;

/** The pose a TeleOp starts from when the auto ended with the robot still moving. */
public class AutoHandoverTest {
    private static final Pose SAVED = new Pose(60, 20, Math.toRadians(90));

    private GoBildaPinpointDriver pinpoint;
    private double now = 0;
    // The robot: where it is, and how fast it turns and slows
    private double x = SAVED.x(), y = SAVED.y(), heading = SAVED.heading();
    private double turnRate = 0, slowing = 0;
    private DeviceStatus status = DeviceStatus.READY;

    @Before
    public void setUp() {
        pinpoint = mock(GoBildaPinpointDriver.class);
        when(pinpoint.getDeviceStatus()).thenAnswer(i -> status);
        when(pinpoint.getPosX(DistanceUnit.INCH)).thenAnswer(i -> x);
        when(pinpoint.getPosY(DistanceUnit.INCH)).thenAnswer(i -> y);
        when(pinpoint.getHeading(any(AngleUnit.class))).thenAnswer(i -> heading);
        when(pinpoint.getHeadingVelocity(any(UnnormalizedAngleUnit.class))).thenAnswer(i -> turnRate);
    }

    private Pose restingPose() {
        return AutoHandover.restingPose(pinpoint, SAVED, () -> now, ms -> {
            double seconds = ms / 1000.0;
            now += seconds;
            heading += turnRate * seconds;
            turnRate = Math.max(0, turnRate - slowing * seconds);
        });
    }

    @Test
    public void waitsForTheTurnToFinishAndUsesTheHeadingItStoppedAt() {
        turnRate = 1.5;
        slowing = 4;
        Pose rest = restingPose();
        assertEquals(0, turnRate, 1e-9);
        assertEquals(heading, rest.heading(), 1e-9);
        assertTrue(Math.toDegrees(rest.heading() - SAVED.heading()) > 10);
        assertTrue(now < AutoHandover.MAX_WAIT_SECONDS);
    }

    @Test
    public void aRobotAlreadyStoppedIsHardlyWaitedFor() {
        x += 2;
        assertEquals(62, restingPose().x(), 1e-9);
        assertTrue(now <= 0.1);
    }

    @Test
    public void aRobotThatNeverStopsIsNotWaitedForForever() {
        turnRate = 0.5;
        Pose rest = restingPose();
        assertEquals(heading, rest.heading(), 1e-9);
        assertEquals(AutoHandover.MAX_WAIT_SECONDS, now, 0.05);
    }

    @Test
    public void aResetPinpointIsNotBelieved() {
        x = 0;
        y = 0;
        heading = 0;
        assertSame(SAVED, restingPose());
    }

    @Test
    public void aFaultyPinpointIsNotBelieved() {
        status = DeviceStatus.FAULT_BAD_READ;
        heading = 0;
        assertSame(SAVED, restingPose());
        assertTrue(now < AutoHandover.MAX_WAIT_SECONDS + 0.05);
    }

    @Test
    public void aPoseThatIsNotANumberIsNotBelieved() {
        x = Double.NaN;
        assertSame(SAVED, restingPose());
    }

    @Test
    public void aBadReadPartWayIsIgnored() {
        // The driver flags a bad read and keeps its old values: the next good reading counts
        status = DeviceStatus.FAULT_BAD_READ;
        doAnswer(i -> {
            if (now > 0.05) status = DeviceStatus.READY;
            return null;
        }).when(pinpoint).update();
        heading += 0.3;
        assertEquals(heading, restingPose().heading(), 1e-9);
    }
}
