package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertFalse;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.drive.CollectAssist;
import org.firstinspires.ftc.teamcode.drive.TeleOpDrive;
import org.firstinspires.ftc.teamcode.flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.gates.Gate;
import org.firstinspires.ftc.teamcode.gates.Gates;
import org.firstinspires.ftc.teamcode.helpers.BulkCache;
import org.firstinspires.ftc.teamcode.intake.Intake;
import org.firstinspires.ftc.teamcode.launch.BallLauncher;
import org.firstinspires.ftc.teamcode.launch.RpmTable;
import org.firstinspires.ftc.teamcode.launch.Shooter;
import org.firstinspires.ftc.teamcode.leds.Leds;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Field;

/** Presses during a collect are ignored, not kept by the gamepad until the collect ends. */
public class MoreThanDrivingTestTeleOpTest {
    private final boolean drawOnField = MoreThanDrivingTestTeleOp.drawOnField;
    private final MoreThanDrivingTestTeleOp teleOp = new MoreThanDrivingTestTeleOp();
    private final TeleOpDrive drive = mock(TeleOpDrive.class);
    private final CollectAssist collect = mock(CollectAssist.class);

    @Before
    public void setUp() throws Exception {
        MoreThanDrivingTestTeleOp.drawOnField = false;
        Follower follower = mock(Follower.class);
        when(follower.pose()).thenReturn(new Pose(48, 72, 0));
        Flywheel launcher = mock(Flywheel.class);
        when(launcher.getHealth()).thenReturn(Flywheel.Health.OK);

        teleOp.gamepad1 = new Gamepad();
        set("bulkCache", mock(BulkCache.class));
        set("follower", follower);
        set("drive", drive);
        set("telemetryM", mock(TelemetryManager.class));
        BallLauncher ballLauncher = new BallLauncher(launcher, mock(RpmTable.class), mock(Gate.class));
        set("shooter", new Shooter(ballLauncher, ballLauncher, mock(Gates.class), mock(LimelightCamera.class)));
        set("intake", mock(Intake.class));
        set("collect", collect);
        set("leds", mock(Leds.class));
    }

    @After
    public void restore() {
        MoreThanDrivingTestTeleOp.drawOnField = drawOnField;
    }

    private void set(String name, Object value) throws Exception {
        Field field = MoreThanDrivingTestTeleOp.class.getDeclaredField(name);
        field.setAccessible(true);
        field.set(teleOp, value);
    }

    /** One loop with these buttons held, as the driver station would send them. */
    private void loop(boolean square, boolean circle) {
        Gamepad sent = new Gamepad();
        sent.x = square;  // the SDK sends the Xbox names and works out the PlayStation ones from them
        sent.b = circle;
        teleOp.gamepad1.fromByteArray(sent.toByteArray());
        teleOp.loop();
    }

    @Test
    public void squareStartsTheAimWhenNotCollecting() {
        loop(true, false);
        verify(drive).startAiming();
    }

    @Test
    public void squareDuringACollectIsForgotten() {
        when(collect.isActive()).thenReturn(true);
        loop(true, false);
        loop(false, false);
        when(collect.isActive()).thenReturn(false);
        loop(false, false);
        verify(drive, never()).startAiming();
    }

    @Test
    public void circleDuringACollectIsForgotten() {
        when(collect.isActive()).thenReturn(true);
        loop(false, true);
        loop(false, false);
        when(collect.isActive()).thenReturn(false);
        // The mocked drive never reads the button, so any press still remembered is still there
        assertFalse(teleOp.gamepad1.circleWasPressed());
    }
}
