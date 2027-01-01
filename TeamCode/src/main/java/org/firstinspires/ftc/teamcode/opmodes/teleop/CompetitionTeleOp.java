package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.commands.DriveCommands;
import org.firstinspires.ftc.teamcode.commands.DriveMixer;
import org.firstinspires.ftc.teamcode.commands.LaunchCommands;
import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.commands.ShotReadiness;
import org.firstinspires.ftc.teamcode.drive.CollectAssist;
import org.firstinspires.ftc.teamcode.drive.StickCancel;
import org.firstinspires.ftc.teamcode.drive.TeleOpDrive;
import org.firstinspires.ftc.teamcode.helpers.BulkCache;
import org.firstinspires.ftc.teamcode.helpers.FieldDrawing;
import org.firstinspires.ftc.teamcode.helpers.MatchState;
import org.firstinspires.ftc.teamcode.helpers.SystemStatus;
import org.firstinspires.ftc.teamcode.intake.Intake;
import org.firstinspires.ftc.teamcode.launch.BallLauncher;
import org.firstinspires.ftc.teamcode.launch.MovingShot;
import org.firstinspires.ftc.teamcode.launch.ScoringPosition;
import org.firstinspires.ftc.teamcode.launch.Shooter;
import org.firstinspires.ftc.teamcode.launch.ShotQuality;
import org.firstinspires.ftc.teamcode.leds.Leds;
import org.firstinspires.ftc.teamcode.leds.RobotState;
import org.firstinspires.ftc.teamcode.vision.Alliance;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;

/**
 * The competition TeleOp, for two drivers. Gamepad 1 is the driver, gamepad 2 the gunner.
 *
 * Driver:
 *   Left stick       Drive                       Right stick  Turn (cancels the gunner's aim)
 *   L1 / R1 held     Crawl / sprint (else walk)  Circle       Field- / robot-centric
 *   Cross            Auto-collect (again, or any stick once they've been let go, cancels); lowers the camera
 *   R2               Intake deploy/stow (during a collect: for when it's over)
 *   L2               Reject a ball, then stow (ends a collect)
 *   Options held     Re-zero the field heading   Triangle     Cancel everything
 * Gunner:
 *   R2 / L2          Launch Pollen / Nectar: queued until ready (again queues another)
 *   R1 held          Fire everything (R2 / L2 do nothing meanwhile)
 *   Square           Auto-aim on/off
 *   D-pad up / down  Camera to shooting / collecting
 *   L1 held          Shoot even if the camera can't confirm that the CELL is up
 *   Triangle         Cancel the queued launches, and retry a launcher with a fault (jammed, or its encoder
 *                    reading nothing)
 * Launches (R2 / L2 / R1) also wait for the aim to lock while auto-aim is on; with it off the
 * gunner is aiming by hand and they only wait for the camera, the flywheel and any collect. If the
 * camera sees no tags for ShotReadiness.tagWaitSeconds (or has failed), the aim and the flywheels
 * go by odometry instead. Auto-aim allows for the robot's movement (MovingShot), so the driver can
 * keep driving: it holds launches back while the robot is changing speed or a moving shot is likely to miss.
 * Launches also wait until the camera confirms that the CELL is up (HiveTracker). R2 / L2's are
 * dropped, with a rumble, if it sees the CELL down or the HIVE tipping, or can't confirm it for
 * LaunchCommands.maxUnsureSeconds; R1's pause. If the Limelight is missing this isn't checked. The LEDs
 * show how good the position is: steady with the CELL confirmed up, blinking before the camera has
 * confirmed it, and red if the CELL is down or the aim has locked without seeing that it's up.
 * During INIT, d-pad left / right on either pad picks red / blue (the last auto's alliance if one ran).
 * Triangle on either pad switches between the last auto's finishing pose and the default starting
 * pose; the telemetry shows how old the saved pose is. With no press the saved pose is used unless it's
 * older than MatchState.maxAgeSeconds. After an auto the pose is kept up to date all through TeleOp, so a
 * restart during the match starts from where the robot is.
 * A launcher fault cuts that launcher's power (jammed) or runs it open loop (encoder fault) until
 * the gunner retries it: the telemetry says which, and the LEDs flash LAUNCHER_FAULT meanwhile.
 * The flywheels idle at idleRPM until a launch is queued or firing, or the aim is on, then run at
 * the RPM for the distance.
 *
 * The rules between the two (who wins, who waits) come from the Ivy commands' requirements and
 * priorities (commands.Requirements), plus the few in rules() below. What the drivers feel and see
 * back is in CompetitionFeedback. The buttons are in CompetitionControls. PracticeTeleOp is this on one gamepad.
 */
@TeleOp(name = "Competition TeleOp", group = "TeleOp")
@Configurable
public class CompetitionTeleOp extends OpMode {

    /** Where the robot starts when no auto has run since the app started. */
    public static Pose startingPose = new Pose(72, 10.44, Math.toRadians(90));
    public static Alliance alliance = Alliance.RED;
    /** How long Options must be held to re-zero the field heading. */
    public static double reZeroHoldSeconds = 0.5;
    /**
     * Flywheel speed while nothing needs a shot soon: no launch queued or firing, no Fire All, no
     * aim. Spinning up from here is quicker than from rest and the motors run cooler. Set it at or
     * above the shooting RPM (about 4000 here) to switch idling off.
     */
    public static double idleRPM = 2500;
    /** Draw the robot on the Panels Field view. It is skipped anyway when no laptop is connected to Panels. */
    public static boolean drawOnField = true;

    // Those that aren't private are read by CompetitionFeedback
    final SystemStatus status = new SystemStatus();
    private BulkCache bulkCache;
    Follower follower;  // null (and drive too) when a drive device is missing
    TeleOpDrive drive;
    private DriveMixer mixer;
    private CompetitionControls controls;

    Shooter shooter;
    MovingShot movingShot;
    final ShotReadiness readiness = new ShotReadiness();

    private Intake intake;
    CollectAssist collect;  // null when the drive is disabled
    private final StickCancel stickCancel = new StickCancel();

    private Leds leds;
    private final ScoringPosition scoringPosition = new ScoringPosition();
    ShotQuality shotQuality;

    // Commands
    private Command manualTranslation, headingLock, cameraUp, cameraDown;
    Command collectCommand, intakeIn, rejectBall;
    DriveCommands.Aim aim;
    LaunchCommands.Launch pollenLaunch, nectarLaunch;
    LaunchCommands.FireAll fireAll;

    /** Set while the gunner cancels their own aim or launch, so it doesn't rumble as "cancelled". */
    private boolean gunnerCancelling = false;
    private final ElapsedTime optionsHeld = new ElapsedTime();
    private boolean optionsWasDown = false, reZeroed = false;
    /** The rumbles, light bars and telemetry. */
    private CompetitionFeedback feedback;
    /** Where the robot stopped after the auto (or a TeleOp after it), or null if no auto has run. */
    private Pose savedPose;
    /** Start from savedPose (true) or the default (false). The driver can change it in INIT. */
    private boolean useSavedPose;
    /** This run follows an auto, so the saved pose is kept up to date in case of a restart. */
    private boolean followsAuto = false;
    /** A launch or aim was scheduled this loop, before the flywheels' targets are set. */
    private boolean shotRequested = false;

    @Override
    public void init() {
        Scheduler.reset();
        bulkCache = new BulkCache(hardwareMap);
        leds = new Leds(hardwareMap);
        if (MatchState.alliance() != null) alliance = MatchState.alliance();
        // Before the follower is made, which recalibrates the Pinpoint: the robot has to have stopped
        useSavedPose = followsAuto = MatchState.hasRecentPose();
        savedPose = MatchState.restingPoseOr(hardwareMap, null);
        follower = TeleOpDrive.createFollower(hardwareMap, savedPose != null ? savedPose : startingPose, status);
        drive = follower != null ? new TeleOpDrive(follower) : null;
        mixer = drive != null ? new DriveMixer(drive) : null;

        // INIT comes between AUTO and TELEOP, when nothing may move: they're put in place at START
        shooter = Shooter.forTeleOp(hardwareMap, alliance);
        intake = Intake.forTeleOp(hardwareMap);
        collect = follower != null ? new CollectAssist(follower, shooter.camera, intake, shooter.poses) : null;

        shooter.check(status);
        status.check("Intake", intake.missingDevices());
        status.check("LEDs", leds.missingDevices());

        movingShot = new MovingShot(shooter.pollen.rpmTable, shooter.nectar.rpmTable);
        feedback = new CompetitionFeedback(this);

        buildCommands();

        telemetry.addData("Status", "Initialized. D-pad left/right picks red/blue.");
        status.addTelemetry(telemetry);
        telemetry.update();
    }

    /** Which button does what. PracticeTeleOp has them all on gamepad 1. */
    CompetitionControls createControls() {
        return new CompetitionControls(gamepad1, gamepad2);
    }

    /** The gamepad that feels what happens to the aim and launches. */
    Gamepad gunnerGamepad() {
        return gamepad2;
    }

    private void buildCommands() {
        controls = createControls();
        LaunchCommands.Conditions conditions = new LaunchCommands.Conditions(shooter.camera, readiness,
                () -> collectCommand != null && collectCommand.isScheduled(),
                // Read the field, as aim is made below. Not aiming means the gunner is aiming by hand.
                () -> aim == null || !aim.isScheduled() || aim.isLocked(),
                () -> controls.shootAnywayHeld() ? HiveTracker.Status.UP : cellStatus());
        pollenLaunch = new LaunchCommands.Launch(shooter.pollen, conditions, this::gunnerCommandEnded, feedback::launchDropped);
        nectarLaunch = new LaunchCommands.Launch(shooter.nectar, conditions, this::gunnerCommandEnded, feedback::launchDropped);
        fireAll = new LaunchCommands.FireAll(conditions, controls::fireAllHeld, shooter.pollen, shooter.nectar);

        intakeIn = RobotCommands.intakeIn(intake);
        rejectBall = RobotCommands.rejectBall(intake);
        cameraUp = RobotCommands.moveCamera(shooter.camera, LimelightCamera.Mode.TAGS);
        cameraDown = RobotCommands.moveCamera(shooter.camera, LimelightCamera.Mode.FLOOR);

        if (drive != null) {
            manualTranslation = DriveCommands.manualTranslation(drive, mixer);
            headingLock = DriveCommands.headingLock(drive, mixer);
            aim = new DriveCommands.Aim(drive, mixer, follower, shooter.aim, movingShot,
                    readiness::hasGivenUpOnTags, shooter.camera, this::gunnerCommandEnded);
        }
        if (collect != null) {
            collectCommand = RobotCommands.collect(collect, end -> feedback.collectOver());
        }
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpadLeftWasPressed() || gamepad2.dpadLeftWasPressed()) alliance = Alliance.RED;
        if (gamepad1.dpadRightWasPressed() || gamepad2.dpadRightWasPressed()) alliance = Alliance.BLUE;
        feedback.showAlliance();
        telemetry.addData("Alliance", alliance + (MatchState.alliance() != null ? " (from the auto)" : ""));
        // A single | (not ||) so both gamepads are always checked: each ...WasPressed() call also
        // clears that button's "pressed" flag, and || would skip gamepad2's check when gamepad1's is true.
        if (gamepad1.triangleWasPressed() | gamepad2.triangleWasPressed()) useSavedPose = !useSavedPose;
        if (savedPose != null) {
            telemetry.addData("Start", useSavedPose ? MatchState.description() : "the default pose");
            telemetry.addData("Saved pose", String.format("%s, saved %.0f s ago (triangle switches)",
                    savedPose, MatchState.ageSeconds()));
        } else {
            telemetry.addData("Start", "the default pose (no auto has run)");
        }
        status.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        if (follower != null) {
            if (savedPose != null && useSavedPose) {
                followsAuto = true;
                // The Pinpoint has been tracking from the auto's finishing pose since INIT, so setting
                // that again would lose any movement since (a push, or the last of the auto's turn)
                follower.update();
            } else {
                follower.setPose(startingPose);
            }
        }
        bulkCache.clear();
        shooter.start();
        intake.allowDeploy();  // and stows it, if the auto left it out
        if (drive != null) {
            drive.setAlliance(alliance);
            drive.start();
            Scheduler.schedule(manualTranslation, headingLock);
        }
    }

    @Override
    public void loop() {
        bulkCache.clear();
        controls.update(aim != null && aim.isScheduled());
        if (follower != null) follower.update();
        Pose pose = follower != null ? follower.pose() : null;
        // Every loop, so the aim and collect have the robot's recent poses when they start
        shooter.update(alliance, pose);

        if (pose != null) {
            shotQuality = scoringPosition.update(alliance, pose.x(), pose.y());
            showShotQuality();
            movingShot.update(shooter.aim.aimPoint(alliance, pose), shooter.heading(), pose, follower.velocity(),
                    scoringPosition.lastChance());
            collect.update(shooter.camera.findBalls(), alliance);
            drive.readDriver(gamepad1, controls.crawlHeld(), controls.sprintHeld());
            if (followsAuto) MatchState.saveFromTeleOp(alliance, pose);
        }
        readiness.update(shooter.camera, shooter.target());
        leds.showLauncherFault(shooter.hasFault());
        leds.update();

        shotRequested = false;
        rules();
        // After rules(), so a launch queued this loop already has its full target: its readiness is
        // judged against that, not against the idle speed it was queued from.
        setFlywheels();
        Scheduler.execute();
        if (mixer != null) mixer.flush();
        if (drawOnField) FieldDrawing.draw(follower);
        feedback.update();
    }

    /** Whether the CELL a shot would go at is up. With no Limelight nothing could confirm it, so it's taken to be. */
    HiveTracker.Status cellStatus() {
        return shooter.camera.isAvailable() ? shooter.cellStatus() : HiveTracker.Status.UP;
    }

    /** The LEDs: how good the position is, as far as the camera can tell that the CELL is up. */
    private void showShotQuality() {
        HiveTracker.Status cell = cellStatus();
        // Aimed at the CELL and still not seeing that it's up
        boolean aimedButUnsure = cell == HiveTracker.Status.UNSURE && aim.isLocked();
        if (cell == HiveTracker.Status.DOWN || aimedButUnsure) {
            leds.setState(RobotState.NO_SHOT);
        } else {
            boolean blink = cell == HiveTracker.Status.UNSURE && shotQuality != ShotQuality.NONE;
            leds.setState(shotQuality.ledState, blink);
        }
    }

    /** Shooting RPM when a shot is wanted or likely (queued, firing or aiming), else idleRPM. */
    private void setFlywheels() {
        boolean wanted = shotRequested || pollenLaunch.isScheduled() || nectarLaunch.isScheduled()
                || fireAll.isScheduled() || (aim != null && aim.isScheduled());
        boolean aiming = aim != null && aim.isScheduled();
        // Only the aim turns the robot to allow for its movement, so with it off the speeds don't either
        double nectarRpm = aiming ? movingShot.nectarRpm() : shooter.rpmFor(shooter.nectar, false);
        double pollenRpm = aiming ? movingShot.pollenRpm() : shooter.rpmFor(shooter.pollen, false);
        // Never above the shooting RPM, so an idleRPM set too high just means no idling
        shooter.nectar.flywheel.runToRPM(wanted ? nectarRpm : Math.min(idleRPM, nectarRpm));
        shooter.pollen.flywheel.runToRPM(wanted ? pollenRpm : Math.min(idleRPM, pollenRpm));
    }

    /** The buttons, and the rules the commands' priorities don't cover. */
    private void rules() {
        boolean collecting = collectCommand != null && collectCommand.isScheduled();

        // Driver
        if (collectCommand != null && controls.collectPressed()) {
            if (collecting) {
                collectCommand.cancel();
            } else {
                // The driver's collect wins: it ends an aim (by priority) and drops queued launches
                cancelLaunches(false);
                Scheduler.schedule(collectCommand);
                stickCancel.reset();
            }
        } else if (collecting && stickCancel.isCancelling(gamepad1)) {
            collectCommand.cancel();
        }
        if (aim != null && aim.isScheduled() && drive.driverCancelsAim()) {
            aim.cancel();  // the driver takes the heading back; the gunner feels it
        }
        if (controls.intakePressed()) toggleIntake();
        if (controls.rejectPressed()) {
            // Cancel intake-in first, or it would deploy the intake again once the reject stows it
            if (intakeIn.isScheduled()) intakeIn.cancel();
            Scheduler.schedule(rejectBall);
        }
        if (controls.cancelEverythingPressed()) cancelEverything();
        reZeroHeading();

        // Gunner
        if (controls.launchPollenPressed()) queueLaunch(pollenLaunch);
        if (controls.launchNectarPressed()) queueLaunch(nectarLaunch);
        if (controls.fireAllPressed() && !fireAll.isScheduled()) {
            cancelLaunches(true);  // it takes over from them, so nothing has gone wrong to rumble about
            Scheduler.schedule(fireAll);
            shotRequested = true;
        }
        if (aim != null && controls.aimPressed()) {
            if (aim.isScheduled()) {
                gunnerCancel(aim);
            } else {
                Scheduler.schedule(aim);
                shotRequested = true;
            }
        }
        if (controls.retryLaunchersPressed()) {
            cancelQueuedLaunches(true);
            retryFaultedLaunchers();
        }
        if (controls.cameraUpPressed()) Scheduler.schedule(cameraUp);  // ends a collect (higher priority)
        if (controls.cameraDownPressed()) {
            // Lowering it cancels the gunner's own aim and launches
            if (aim != null && aim.isScheduled()) gunnerCancel(aim);
            cancelLaunches(true);
            Scheduler.schedule(cameraDown);
        }
    }

    /**
     * Clears each launcher's fault so it runs closed loop again. If the wheel is still jammed, or its
     * encoder still reads nothing, the fault comes back after Flywheel.faultSeconds.
     */
    private void retryFaultedLaunchers() {
        if (!shooter.hasFault()) return;
        for (BallLauncher launcher : new BallLauncher[]{shooter.pollen, shooter.nectar}) {
            if (launcher.hasFault()) launcher.flywheel.reset();
        }
        feedback.launcherRetried();
    }

    /** Deploy or stow the intake. During a collect, which is using it, this is for when the collect is over. */
    private void toggleIntake() {
        boolean deploy = !intakeIn.isScheduled();
        if (deploy) {
            if (rejectBall.isScheduled()) return;  // it's about to stow
            Scheduler.schedule(intakeIn);
        } else {
            intakeIn.cancel();
        }
        if (collect != null) collect.setDeployedAfter(deploy);
    }

    /** Launch a ball, after any that this launcher already has waiting. The gunner's triangle cancels them. */
    private void queueLaunch(LaunchCommands.Launch launch) {
        if (fireAll.isScheduled()) return;  // already firing both: a single launch would end it
        if (launch.isScheduled()) {
            if (!launch.addBall()) return;  // no rumble: as many as the robot can hold are waiting
        } else {
            Scheduler.schedule(launch);
            shotRequested = true;
        }
        feedback.launchQueued();
    }

    /** Cancel queued single launches and fire-everything. Quietly if it's the gunner's doing. */
    private void cancelLaunches(boolean byGunner) {
        cancelQueuedLaunches(byGunner);
        if (fireAll.isScheduled()) fireAll.cancel();
    }

    private void cancelQueuedLaunches(boolean byGunner) {
        for (Command launch : new Command[]{pollenLaunch, nectarLaunch}) {
            if (launch.isScheduled()) {
                if (byGunner) gunnerCancel(launch); else launch.cancel();
            }
        }
    }

    private void gunnerCancel(Command command) {
        gunnerCancelling = true;
        command.cancel();
        gunnerCancelling = false;
    }

    /** An aim or launch ended: the gunner feels it if someone else cancelled it. */
    private void gunnerCommandEnded(EndCondition end) {
        if (end == EndCondition.INTERRUPTED && !gunnerCancelling) {
            feedback.gunnerCancelled();
        }
    }

    private void cancelEverything() {
        if (collectCommand != null && collectCommand.isScheduled()) collectCommand.cancel();
        if (aim != null && aim.isScheduled()) aim.cancel();
        cancelLaunches(false);
        if (intakeIn.isScheduled()) intakeIn.cancel();
        if (rejectBall.isScheduled()) rejectBall.cancel();
        intake.stow();
        raiseCameraIfFree();
    }

    /** Nothing needs the floor view: put the camera up, so the flywheels get the tags' distance. */
    private void raiseCameraIfFree() {
        boolean collecting = collectCommand != null && collectCommand.isScheduled();
        if (!collecting && !cameraDown.isScheduled()) shooter.camera.setMode(LimelightCamera.Mode.TAGS);
    }

    private void reZeroHeading() {
        if (drive == null) return;
        if (gamepad1.options) {
            if (!optionsWasDown) {
                optionsHeld.reset();
                reZeroed = false;
            }
            if (!reZeroed && optionsHeld.seconds() >= reZeroHoldSeconds) {
                drive.resetFieldHeading();
                reZeroed = true;
                feedback.headingReZeroed();
            }
        }
        optionsWasDown = gamepad1.options;
    }

    @Override
    public void stop() {
        Scheduler.reset();
        intake.stow();
        shooter.camera.stop();
    }
}
