package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.mockingDetails;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.commands.DriveMixer;
import org.firstinspires.ftc.teamcode.drive.CollectAssist;
import org.firstinspires.ftc.teamcode.drive.TeleOpDrive;
import org.firstinspires.ftc.teamcode.flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.gates.Gate;
import org.firstinspires.ftc.teamcode.gates.Gates;
import org.firstinspires.ftc.teamcode.helpers.BulkCache;
import org.firstinspires.ftc.teamcode.helpers.MatchState;
import org.firstinspires.ftc.teamcode.intake.Intake;
import org.firstinspires.ftc.teamcode.launch.BallLauncher;
import org.firstinspires.ftc.teamcode.launch.MovingShot;
import org.firstinspires.ftc.teamcode.launch.RpmTable;
import org.firstinspires.ftc.teamcode.launch.Shooter;
import org.firstinspires.ftc.teamcode.leds.Leds;
import org.firstinspires.ftc.teamcode.vision.Alliance;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Method;

/** What the drivers' buttons do together, with the real commands and auto-collect and pretend hardware. */
public class CompetitionTeleOpTest {
    private final boolean drawOnField = CompetitionTeleOp.drawOnField;
    private final CompetitionTeleOp teleOp = new CompetitionTeleOp();
    private final Follower follower = mock(Follower.class);
    private final LimelightCamera camera = mock(LimelightCamera.class);
    private final Intake intake = mock(Intake.class);
    private final CompetitionFeedback feedback = mock(CompetitionFeedback.class);

    private Intake.State intakeState = Intake.State.STOWED;
    private LimelightCamera.Mode cameraMode = LimelightCamera.Mode.TAGS;
    private Pose pose = new Pose(72, 40, 0);

    @Before
    public void setUp() throws Exception {
        Scheduler.reset();
        MatchState.clear();
        CompetitionTeleOp.drawOnField = false;
        when(follower.pose()).thenAnswer(i -> pose);
        when(follower.twist()).thenReturn(Twist.zero());
        when(follower.velocity()).thenReturn(Velocity.zero());

        when(camera.isAvailable()).thenReturn(true);
        when(camera.isFloorAvailable()).thenReturn(true);
        when(camera.isSettled()).thenReturn(true);
        when(camera.getMode()).thenAnswer(i -> cameraMode);
        doAnswer(i -> cameraMode = i.getArgument(0)).when(camera).setMode(any());

        when(intake.getState()).thenAnswer(i -> intakeState);
        when(intake.isDeployed()).thenAnswer(i -> intakeState != Intake.State.STOWED);
        when(intake.isRejecting()).thenAnswer(i -> intakeState == Intake.State.REJECTING);
        doAnswer(i -> intakeState = Intake.State.DEPLOYED).when(intake).deploy();
        doAnswer(i -> intakeState = Intake.State.REJECTING).when(intake).reject();
        doAnswer(i -> intakeState = Intake.State.STOWED).when(intake).stow();

        Shooter shooter = new Shooter(launcher(), launcher(), mock(Gates.class), camera);
        TeleOpDrive drive = new TeleOpDrive(follower);
        teleOp.gamepad1 = mock(Gamepad.class);
        teleOp.gamepad2 = mock(Gamepad.class);
        set("bulkCache", mock(BulkCache.class));
        set("follower", follower);
        set("drive", drive);
        set("mixer", new DriveMixer(drive));
        set("shooter", shooter);
        set("movingShot", mock(MovingShot.class));
        set("intake", intake);
        set("collect", new CollectAssist(follower, camera, intake, shooter.poses));
        set("leds", mock(Leds.class));
        set("feedback", feedback);
        Method buildCommands = CompetitionTeleOp.class.getDeclaredMethod("buildCommands");
        buildCommands.setAccessible(true);
        buildCommands.invoke(teleOp);
        teleOp.start();
        teleOp.loop();
    }

    @After
    public void tearDown() {
        Scheduler.reset();
        MatchState.clear();
        CompetitionTeleOp.drawOnField = drawOnField;
    }

    private static BallLauncher launcher() {
        Flywheel flywheel = mock(Flywheel.class);
        when(flywheel.getHealth()).thenReturn(Flywheel.Health.OK);
        return new BallLauncher(flywheel, mock(RpmTable.class), mock(Gate.class));
    }

    private void set(String name, Object value) throws Exception {
        Field field = CompetitionTeleOp.class.getDeclaredField(name);
        field.setAccessible(true);
        field.set(teleOp, value);
    }

    // Each presses a button for one loop, then runs another

    private void cross() {
        when(teleOp.gamepad1.crossWasPressed()).thenReturn(true, false);
        loops();
    }

    private void driverR2() {
        when(teleOp.gamepad1.rightTriggerWasPressed()).thenReturn(true, false);
        loops();
    }

    private void driverL2() {
        when(teleOp.gamepad1.leftTriggerWasPressed()).thenReturn(true, false);
        loops();
    }

    private void square() {
        when(teleOp.gamepad2.squareWasPressed()).thenReturn(true, false);
        loops();
    }

    private void gunnerR2() {
        when(teleOp.gamepad2.rightTriggerWasPressed()).thenReturn(true, false);
        loops();
    }

    private void holdR1() {
        when(teleOp.gamepad2.rightBumperWasPressed()).thenReturn(true, false);
        teleOp.gamepad2.right_bumper = true;
        loops();
    }

    private void loops() {
        teleOp.loop();
        teleOp.loop();
    }

    /** Whether the sticks are driving the wheels this loop. */
    private boolean driverIsDriving() {
        clearInvocations(follower);
        teleOp.loop();
        return mockingDetails(follower).getInvocations().stream()
                .anyMatch(i -> i.getMethod().getName().equals("manual"));
    }

    private boolean collecting() {
        return teleOp.collectCommand.isScheduled() && teleOp.collect.isActive();
    }

    @Test
    public void cancellingAQueuedAimLeavesTheCollectDriving() {
        cross();
        square();
        assertTrue(teleOp.aim.isScheduled());
        square();
        assertFalse(teleOp.aim.isScheduled());
        assertTrue(collecting());
        assertFalse(driverIsDriving());
    }

    @Test
    public void aQueuedAimStartsWhenTheCollectEnds() {
        cross();
        square();
        cross();
        assertTrue(Scheduler.isRunning(teleOp.aim));
    }

    @Test
    public void stowingDuringACollectWaitsForItToFinish() {
        driverR2();
        cross();
        driverR2();
        assertTrue(collecting());
        assertEquals(Intake.State.DEPLOYED, intakeState);
        assertFalse(driverIsDriving());
        cross();
        assertFalse(collecting());
        assertEquals(Intake.State.STOWED, intakeState);
    }

    @Test
    public void theIntakeStaysOutAfterACollectIfItWasOutBefore() {
        driverR2();
        cross();
        cross();
        assertEquals(Intake.State.DEPLOYED, intakeState);
        assertTrue(Scheduler.isRunning(teleOp.intakeIn));
    }

    @Test
    public void deployingDuringACollectLeavesTheIntakeOutAfterwards() {
        cross();
        driverR2();
        assertTrue(collecting());
        assertFalse(driverIsDriving());
        cross();
        assertEquals(Intake.State.DEPLOYED, intakeState);
        assertTrue(Scheduler.isRunning(teleOp.intakeIn));
    }

    @Test
    public void stowingThenDeployingDuringACollectLeavesTheIntakeOut() {
        driverR2();
        cross();
        driverR2();
        driverR2();
        assertTrue(collecting());
        cross();
        assertEquals(Intake.State.DEPLOYED, intakeState);
    }

    @Test
    public void rejectingDuringACollectEndsIt() {
        driverR2();
        cross();
        driverL2();
        assertFalse(collecting());
        assertEquals(Intake.State.REJECTING, intakeState);
        assertTrue(driverIsDriving());
    }

    @Test
    public void crossWithAStickHeldStartsACollect() {
        teleOp.gamepad1.left_stick_y = -1;
        cross();
        loops();
        assertTrue(collecting());
        // Let go, then moved: now it cancels
        teleOp.gamepad1.left_stick_y = 0;
        teleOp.loop();
        assertTrue(collecting());
        teleOp.gamepad1.left_stick_y = -1;
        teleOp.loop();
        assertFalse(collecting());
    }

    @Test
    public void aLightTouchOfTheRightStickKeepsTheAim() {
        square();
        teleOp.gamepad1.right_stick_x = 0.1f;
        loops();
        assertTrue(teleOp.aim.isScheduled());
        teleOp.gamepad1.right_stick_x = 0.5f;
        teleOp.loop();
        assertFalse(teleOp.aim.isScheduled());
        verify(feedback).gunnerCancelled();
    }

    @Test
    public void fireAllTakesOverFromAQueuedLaunchWithoutACancelledRumble() {
        gunnerR2();
        assertTrue(teleOp.pollenLaunch.isScheduled());
        holdR1();
        assertTrue(teleOp.fireAll.isScheduled());
        assertFalse(teleOp.pollenLaunch.isScheduled());
        verify(feedback, never()).gunnerCancelled();
    }

    @Test
    public void pressingLaunchAgainQueuesAnotherBall() {
        gunnerR2();
        gunnerR2();
        assertEquals(2, teleOp.pollenLaunch.waiting());
        verify(feedback, times(2)).launchQueued();
        verify(feedback, never()).gunnerCancelled();
    }

    @Test
    public void theGunnersTriangleCancelsQueuedLaunchesQuietly() {
        gunnerR2();
        gunnerR2();
        when(teleOp.gamepad2.triangleWasPressed()).thenReturn(true, false);
        loops();
        assertFalse(teleOp.pollenLaunch.isScheduled());
        verify(feedback, never()).gunnerCancelled();
    }

    @Test
    public void aSingleLaunchButtonDoesNotEndFireAll() {
        holdR1();
        gunnerR2();
        assertTrue(teleOp.fireAll.isScheduled());
        assertFalse(teleOp.pollenLaunch.isScheduled());
    }

    @Test
    public void stowingTheIntakeLeavesTheCameraWhereTheGunnerPutIt() {
        driverR2();
        when(teleOp.gamepad2.dpadDownWasPressed()).thenReturn(true, false);
        loops();
        assertEquals(LimelightCamera.Mode.FLOOR, cameraMode);
        driverR2();
        assertEquals(Intake.State.STOWED, intakeState);
        assertEquals(LimelightCamera.Mode.FLOOR, cameraMode);
    }

    @Test
    public void afterAnAutoThePoseIsKeptUpToDateForARestart() throws Exception {
        MatchState.save(Alliance.RED, new Pose(40, 26, 0));
        set("savedPose", MatchState.pose());
        set("useSavedPose", true);
        teleOp.start();
        pose = new Pose(110, 100, 1);
        teleOp.loop();
        assertEquals(pose, MatchState.pose());
        assertTrue(MatchState.hasRecentPose());
    }

    @Test
    public void withNoAutoNothingIsSavedSoPracticeRunsStartFromTheDefault() {
        teleOp.loop();
        assertNull(MatchState.pose());
    }
}
