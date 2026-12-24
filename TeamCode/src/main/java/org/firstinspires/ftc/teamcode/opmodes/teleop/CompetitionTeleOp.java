package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.commands.DriveCommands;
import org.firstinspires.ftc.teamcode.commands.DriveMixer;
import org.firstinspires.ftc.teamcode.commands.LaunchCommands;
import org.firstinspires.ftc.teamcode.commands.Requirements;
import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.commands.ShotReadiness;
import org.firstinspires.ftc.teamcode.drive.CollectAssist;
import org.firstinspires.ftc.teamcode.drive.TeleOpDrive;
import org.firstinspires.ftc.teamcode.flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.gates.Gates;
import org.firstinspires.ftc.teamcode.helpers.BulkCache;
import org.firstinspires.ftc.teamcode.helpers.FieldDrawing;
import org.firstinspires.ftc.teamcode.helpers.MatchState;
import org.firstinspires.ftc.teamcode.helpers.SystemStatus;
import org.firstinspires.ftc.teamcode.intake.Intake;
import org.firstinspires.ftc.teamcode.launch.LaunchModel;
import org.firstinspires.ftc.teamcode.launch.MovingShot;
import org.firstinspires.ftc.teamcode.launch.RpmTable;
import org.firstinspires.ftc.teamcode.launch.ScoringPosition;
import org.firstinspires.ftc.teamcode.launch.ShotQuality;
import org.firstinspires.ftc.teamcode.leds.Leds;
import org.firstinspires.ftc.teamcode.leds.RobotState;
import org.firstinspires.ftc.teamcode.vision.Alliance;
import org.firstinspires.ftc.teamcode.vision.HiveAim;
import org.firstinspires.ftc.teamcode.vision.HiveTarget;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;

/**
 * The competition TeleOp, for two drivers. Gamepad 1 is the driver, gamepad 2 the gunner.
 *
 * Driver:
 *   Left stick       Drive                       Right stick  Turn (cancels the gunner's aim)
 *   L1 / R1 held     Crawl / sprint (else walk)  Circle       Field- / robot-centric
 *   Cross            Auto-collect (again, or any stick, cancels); lowers the camera
 *   R2               Intake deploy/stow          L2           Reject a ball, then stow
 *   Options held     Re-zero the field heading   Triangle     Cancel everything
 * Gunner:
 *   R2 / L2          Launch Pollen / Nectar: queued until ready (again cancels)
 *   R1 held          Fire everything             Square       Auto-aim on/off
 *   D-pad up / down  Camera to shooting / collecting
 *   Triangle         Retry a launcher with a fault (jammed, or its encoder reading nothing)
 * Launches (R2 / L2 / R1) also wait for the aim to lock while auto-aim is on; with it off the
 * gunner is aiming by hand and they only wait for the camera, the flywheel and any collect. If the
 * camera sees no tags for ShotReadiness.tagWaitSeconds (or has failed), the aim and the flywheels
 * go by odometry instead. Auto-aim allows for the robot's movement (MovingShot), so the driver can
 * keep driving: it holds launches back while the robot is changing speed or a moving shot is likely to miss.
 * During INIT, d-pad left / right on either pad picks red / blue (the last auto's alliance if one ran).
 * Triangle on either pad switches between the last auto's finishing pose and the default starting
 * pose; the telemetry shows how old the saved pose is. With no press the saved pose is used,
 * however old, so check the age if you have restarted the match without an auto.
 * A launcher fault cuts that launcher's power (jammed) or runs it open loop (encoder fault) until
 * the gunner retries it: the telemetry says which, and the LEDs flash LAUNCHER_FAULT meanwhile.
 * The flywheels idle at idleRPM until a launch is queued or firing, or the aim is on, then run at
 * the RPM for the distance.
 *
 * The rules between the two (who wins, who waits) come from the Ivy commands' requirements and
 * priorities (commands.Requirements), plus the few in rules() below. More Than Driving Test is the
 * one-gamepad version.
 */
@TeleOp(name = "Competition TeleOp", group = "TeleOp")
@Configurable
public class CompetitionTeleOp extends OpMode {

    /** Where the robot starts when no auto has run since the app started. */
    public static Pose startingPose = new Pose(72, 10.44, Math.toRadians(90));
    public static Alliance alliance = Alliance.RED;
    /** How long Options must be held to re-zero the field heading. */
    public static double reZeroHoldSeconds = 0.5;
    /** A stick moved further than this cancels an auto-collect. */
    public static double stickCancel = 0.2;
    /**
     * Flywheel speed while nothing needs a shot soon: no launch queued or firing, no Fire All, no
     * aim. Spinning up from here is quicker than from rest and the motors run cooler. Set it at or
     * above the shooting RPM (about 4000 here) to switch idling off.
     */
    public static double idleRPM = 1500;
    /** Draw the robot on the Panels Field view. It is skipped anyway when no laptop is connected to Panels. */
    public static boolean drawOnField = true;

    // Rumbles (ms)
    public static int queuedRumbleMs = 120;
    public static int lockedRumbleMs = 300;
    public static int cancelledRumbleMs = 700;
    public static int collectOverRumbleMs = 300;

    /** While a launcher has a fault, the LEDs flash LAUNCHER_FAULT this often, for FAULT_FLASH_SECONDS. */
    private static final double FAULT_FLASH_INTERVAL_SECONDS = 2.0;
    private static final double FAULT_FLASH_SECONDS = 0.3;

    /** The SDK's Gamepad.LED_DURATION_CONTINUOUS. */
    private static final int LED_CONTINUOUS = -1;

    private final SystemStatus status = new SystemStatus();
    private BulkCache bulkCache;
    private Follower follower;  // null (and drive too) when a drive device is missing
    private TeleOpDrive drive;
    private DriveMixer mixer;
    private TelemetryManager telemetryM;

    private Flywheel pollenLauncher;
    private Flywheel nectarLauncher;
    private RpmTable pollenRpmTable;
    private RpmTable nectarRpmTable;
    private Gates gates;

    private LimelightCamera camera;
    private HiveTarget hiveTarget;
    private final HiveAim hiveAim = new HiveAim();
    private MovingShot movingShot;
    /** The field point the flywheels' speed is for, or null when it's odometry's nearest CELL. */
    private double[] shotPoint;
    private final ShotReadiness readiness = new ShotReadiness();

    private Intake intake;
    private CollectAssist collect;  // null when the drive is disabled

    private Leds leds;
    private final ScoringPosition scoringPosition = new ScoringPosition();
    private ShotQuality shotQuality;

    // Commands
    private Command manualTranslation, headingLock, collectCommand, intakeIn, rejectBall, cameraUp, cameraDown;
    private DriveCommands.Aim aim;
    private LaunchCommands.Launch pollenLaunch, nectarLaunch;
    private LaunchCommands.FireAll fireAll;

    /** Set while the gunner cancels their own aim or launch, so it doesn't rumble as "cancelled". */
    private boolean gunnerCancelling = false;
    private final ElapsedTime optionsHeld = new ElapsedTime();
    private final ElapsedTime faultFlashTimer = new ElapsedTime();
    private boolean optionsWasDown = false, reZeroed = false;
    private String lastFeedback = "";
    /** Where the robot stopped after the auto, or null if none has run. */
    private Pose autoPose;
    /** The driver's INIT choice: start from where the auto finished (true) or the default (false). */
    private boolean useSavedPose = true;
    /** A launch or aim was scheduled this loop, before the flywheels' targets are set. */
    private boolean shotRequested = false;

    @Override
    public void init() {
        Scheduler.reset();
        bulkCache = new BulkCache(hardwareMap);
        leds = new Leds(hardwareMap);
        if (MatchState.alliance() != null) alliance = MatchState.alliance();
        // Before the follower is made, which recalibrates the Pinpoint: the robot has to have stopped
        autoPose = MatchState.restingPoseOr(hardwareMap, null);
        follower = TeleOpDrive.createFollower(hardwareMap, autoPose != null ? autoPose : startingPose, status);
        drive = follower != null ? new TeleOpDrive(follower) : null;
        mixer = drive != null ? new DriveMixer(drive) : null;
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        nectarLauncher = Flywheel.nectar(hardwareMap);
        pollenLauncher = Flywheel.pollen(hardwareMap);
        gates = new Gates(hardwareMap);
        camera = new LimelightCamera(hardwareMap, alliance);
        intake = new Intake(hardwareMap);
        collect = follower != null ? new CollectAssist(follower, camera, intake) : null;

        status.check("Nectar launcher", nectarLauncher.missingDevices());
        status.check("Pollen launcher", pollenLauncher.missingDevices());
        status.check("Feed gates", gates.missingDevices());
        status.check("Vision", camera.missingDevices());
        status.check("Floor vision (collect)", camera.floorMissingDevices());
        status.check("Intake", intake.missingDevices());
        status.check("LEDs", leds.missingDevices());

        pollenRpmTable = new RpmTable(LaunchModel.Launcher.POLLEN);
        nectarRpmTable = new RpmTable(LaunchModel.Launcher.NECTAR);
        movingShot = new MovingShot(pollenRpmTable, nectarRpmTable);

        buildCommands();

        telemetry.addData("Status", "Initialized. D-pad left/right picks red/blue.");
        status.addTelemetry(telemetry);
        telemetry.update();
    }

    private void buildCommands() {
        LaunchCommands.Conditions conditions = new LaunchCommands.Conditions(camera, readiness,
                () -> collectCommand != null && collectCommand.isScheduled(),
                // Read the field, as aim is made below. Not aiming means the gunner is aiming by hand.
                () -> aim == null || !aim.isScheduled() || aim.isLocked());
        LaunchCommands.Launcher pollen = new LaunchCommands.Launcher("Pollen", pollenLauncher,
                gates::feedPollen, gates::isPollenOpen, Requirements.POLLEN_GATE);
        LaunchCommands.Launcher nectar = new LaunchCommands.Launcher("Nectar", nectarLauncher,
                gates::feedNectar, gates::isNectarOpen, Requirements.NECTAR_GATE);
        pollenLaunch = new LaunchCommands.Launch(pollen, conditions, this::gunnerCommandEnded);
        nectarLaunch = new LaunchCommands.Launch(nectar, conditions, this::gunnerCommandEnded);
        fireAll = new LaunchCommands.FireAll(conditions, () -> gamepad2.right_bumper, pollen, nectar);

        intakeIn = RobotCommands.intakeIn(intake);
        rejectBall = RobotCommands.rejectBall(intake);
        cameraUp = RobotCommands.moveCamera(camera, LimelightCamera.Mode.TAGS);
        cameraDown = RobotCommands.moveCamera(camera, LimelightCamera.Mode.FLOOR);

        if (drive != null) {
            manualTranslation = DriveCommands.manualTranslation(drive, mixer);
            headingLock = DriveCommands.headingLock(drive, mixer);
            aim = new DriveCommands.Aim(drive, mixer, follower, hiveAim, movingShot,
                    readiness::hasGivenUpOnTags, camera, this::gunnerCommandEnded);
        }
        if (collect != null) {
            collectCommand = RobotCommands.collect(collect, end -> feedback(gamepad1, collectOverRumbleMs, "Driver: collect over"));
        }
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpadLeftWasPressed() || gamepad2.dpadLeftWasPressed()) alliance = Alliance.RED;
        if (gamepad1.dpadRightWasPressed() || gamepad2.dpadRightWasPressed()) alliance = Alliance.BLUE;
        double[] colour = allianceColour();
        gamepad1.setLedColor(colour[0], colour[1], colour[2], LED_CONTINUOUS);
        gamepad2.setLedColor(colour[0], colour[1], colour[2], LED_CONTINUOUS);
        telemetry.addData("Alliance", alliance + (MatchState.alliance() != null ? " (from the auto)" : ""));
        // A single | (not ||) so both gamepads are always checked: each ...WasPressed() call also
        // clears that button's "pressed" flag, and || would skip gamepad2's check when gamepad1's is true.
        if (gamepad1.triangleWasPressed() | gamepad2.triangleWasPressed()) useSavedPose = !useSavedPose;
        if (autoPose != null) {
            telemetry.addData("Start", useSavedPose ? "where the auto finished" : "the default pose");
            telemetry.addData("Saved pose", String.format("%s, saved %.0f s ago (triangle switches)",
                    autoPose, MatchState.ageSeconds()));
        } else {
            telemetry.addData("Start", "the default pose (no auto has run)");
        }
        status.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        if (follower != null) {
            if (autoPose != null && useSavedPose) {
                // The Pinpoint has been tracking from the auto's finishing pose since INIT, so setting
                // that again would lose any movement since (a push, or the last of the auto's turn)
                follower.update();
            } else {
                follower.setPose(startingPose);
            }
        }
        bulkCache.clear();
        nectarLauncher.reset();
        pollenLauncher.reset();
        intake.allowDeploy();  // the intake stays stowed through INIT
        if (drive != null) {
            drive.start();
            Scheduler.schedule(manualTranslation, headingLock);
        }
    }

    @Override
    public void loop() {
        bulkCache.clear();
        camera.setAlliance(alliance);
        hiveTarget = camera.findTarget();

        Pose pose = follower != null ? follower.pose() : null;
        gates.update();

        if (follower != null) {
            follower.update();
            pose = follower.pose();
            shotQuality = scoringPosition.update(alliance, pose.x(), pose.y());
            leds.setState(shotQuality.ledState);
            // Every loop, so they have the robot's recent poses when an aim or collect starts
            double stillHeading = hiveAim.update(alliance, hiveTarget, pose);
            movingShot.update(hiveAim.aimPoint(alliance, pose), stillHeading, pose, follower.velocity(),
                    scoringPosition.lastChance());
            collect.update(camera.findBalls(), alliance);
            drive.readDriver(gamepad1);
        }
        readiness.update(camera, hiveTarget);
        if (hasLauncherFault() && faultFlashTimer.seconds() > FAULT_FLASH_INTERVAL_SECONDS) {
            leds.flash(RobotState.LAUNCHER_FAULT, FAULT_FLASH_SECONDS);
            faultFlashTimer.reset();
        }
        leds.update();

        shotRequested = false;
        rules();
        // After rules(), so a launch queued this loop already has its full target: its readiness is
        // judged against that, not against the idle speed it was queued from.
        setFlywheels(pose);
        Scheduler.execute();
        if (mixer != null) mixer.flush();
        if (drawOnField) FieldDrawing.draw(follower);
        showLightBars();

        if (telemetryM.getShouldUpdateLines()) {
            showTelemetry();
        }
    }

    /** Shooting RPM when a shot is wanted or likely (queued, firing or aiming), else idleRPM. */
    private void setFlywheels(Pose pose) {
        boolean wanted = shotRequested || pollenLaunch.isScheduled() || nectarLaunch.isScheduled()
                || fireAll.isScheduled() || (aim != null && aim.isScheduled());
        boolean aiming = aim != null && aim.isScheduled();
        shotPoint = hiveAim.shotPoint(aiming);
        // Only the aim turns the robot to allow for its movement, so with it off the speeds don't either
        double nectarRpm = aiming ? movingShot.nectarRpm() : nectarRpmTable.rpmFor(shotPoint, hiveTarget, alliance, pose);
        double pollenRpm = aiming ? movingShot.pollenRpm() : pollenRpmTable.rpmFor(shotPoint, hiveTarget, alliance, pose);
        // Never above the shooting RPM, so an idleRPM set too high just means no idling
        nectarLauncher.runToRPM(wanted ? nectarRpm : Math.min(idleRPM, nectarRpm));
        pollenLauncher.runToRPM(wanted ? pollenRpm : Math.min(idleRPM, pollenRpm));
    }

    /** The buttons, and the rules the commands' priorities don't cover. */
    private void rules() {
        boolean collecting = collectCommand != null && collectCommand.isScheduled();

        // Driver
        if (collectCommand != null && gamepad1.crossWasPressed()) {
            if (collecting) {
                collectCommand.cancel();
            } else {
                // The driver's collect wins: it ends an aim (by priority) and drops queued launches
                cancelLaunches(false);
                Scheduler.schedule(collectCommand);
            }
        } else if (collecting && sticksMoved()) {
            collectCommand.cancel();
        }
        if (aim != null && aim.isScheduled() && drive.driverTurning()) {
            aim.cancel();  // the driver takes the heading back; the gunner feels it
        }
        if (gamepad1.rightTriggerWasPressed()) {
            if (intakeIn.isScheduled()) {
                intakeIn.cancel();
                raiseCameraIfFree();
            } else {
                Scheduler.schedule(intakeIn);
            }
        }
        if (gamepad1.leftTriggerWasPressed()) {
            // Cancel intake-in first, or it would deploy the intake again once the reject stows it
            if (intakeIn.isScheduled()) intakeIn.cancel();
            Scheduler.schedule(rejectBall);
        }
        if (gamepad1.triangleWasPressed()) cancelEverything();
        reZeroHeading();

        // Gunner
        if (gamepad2.rightTriggerWasPressed()) toggleLaunch(pollenLaunch);
        if (gamepad2.leftTriggerWasPressed()) toggleLaunch(nectarLaunch);
        if (gamepad2.rightBumperWasPressed() && !fireAll.isScheduled()) {
            Scheduler.schedule(fireAll);
            shotRequested = true;
        }
        if (aim != null && gamepad2.squareWasPressed()) {
            if (aim.isScheduled()) {
                gunnerCancel(aim);
            } else {
                Scheduler.schedule(aim);
                shotRequested = true;
            }
        }
        if (gamepad2.triangleWasPressed()) retryFaultedLaunchers();
        if (gamepad2.dpadUpWasPressed()) Scheduler.schedule(cameraUp);  // ends a collect (higher priority)
        if (gamepad2.dpadDownWasPressed()) {
            // Lowering it cancels the gunner's own aim and launches
            if (aim != null && aim.isScheduled()) gunnerCancel(aim);
            cancelLaunches(true);
            Scheduler.schedule(cameraDown);
        }
    }

    private boolean hasLauncherFault() {
        return pollenLauncher.getHealth() != Flywheel.Health.OK || nectarLauncher.getHealth() != Flywheel.Health.OK;
    }

    /**
     * Clears each launcher's fault so it runs closed loop again. If the wheel is still jammed, or its
     * encoder still reads nothing, the fault comes back after Flywheel.faultSeconds.
     */
    private void retryFaultedLaunchers() {
        if (!hasLauncherFault()) return;
        for (Flywheel launcher : new Flywheel[]{pollenLauncher, nectarLauncher}) {
            if (launcher.getHealth() != Flywheel.Health.OK) launcher.reset();
        }
        feedback(gamepad2, queuedRumbleMs, "Gunner: launcher fault retried");
    }

    private void toggleLaunch(LaunchCommands.Launch launch) {
        if (launch.isScheduled()) {
            gunnerCancel(launch);
        } else {
            Scheduler.schedule(launch);
            shotRequested = true;
            feedback(gamepad2, queuedRumbleMs, "Gunner: launch queued");
        }
    }

    /** Cancel queued single launches and fire-everything. Quietly if it's the gunner's doing. */
    private void cancelLaunches(boolean byGunner) {
        for (Command launch : new Command[]{pollenLaunch, nectarLaunch}) {
            if (launch.isScheduled()) {
                if (byGunner) gunnerCancel(launch); else launch.cancel();
            }
        }
        if (fireAll.isScheduled()) fireAll.cancel();
    }

    private void gunnerCancel(Command command) {
        gunnerCancelling = true;
        command.cancel();
        gunnerCancelling = false;
    }

    /** An aim or launch ended: the gunner feels it if someone else cancelled it. */
    private void gunnerCommandEnded(EndCondition end) {
        if (end == EndCondition.INTERRUPTED && !gunnerCancelling) {
            feedback(gamepad2, cancelledRumbleMs, "Gunner: cancelled");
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
        if (!collecting && !cameraDown.isScheduled()) camera.setMode(LimelightCamera.Mode.TAGS);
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
                feedback(gamepad1, queuedRumbleMs, "Driver: field heading re-zeroed");
            }
        }
        optionsWasDown = gamepad1.options;
    }

    private boolean sticksMoved() {
        return Math.abs(gamepad1.left_stick_x) > stickCancel || Math.abs(gamepad1.left_stick_y) > stickCancel
                || Math.abs(gamepad1.right_stick_x) > stickCancel;
    }

    private void feedback(Gamepad gamepad, int rumbleMs, String what) {
        gamepad.rumble(rumbleMs);
        lastFeedback = what;
    }

    // Light bars: the gunner's shows the aim and launches, the driver's the collect and intake
    private boolean wasLocked = false;

    private void showLightBars() {
        boolean locked = aim != null && aim.isLocked();
        if (locked && !wasLocked) feedback(gamepad2, lockedRumbleMs, "Gunner: aim locked");
        wasLocked = locked;

        double[] gunner;
        if (locked) gunner = new double[]{0, 1, 0};
        else if (aim != null && aim.isScheduled()) gunner = new double[]{0, 0.4, 1};
        else if (pollenLaunch.isWaiting() || nectarLaunch.isWaiting() || fireAll.isScheduled()) gunner = new double[]{1, 0.6, 0};
        else gunner = dim(allianceColour());
        gamepad2.setLedColor(gunner[0], gunner[1], gunner[2], LED_CONTINUOUS);

        double[] driver;
        if (collectCommand != null && collectCommand.isScheduled()) driver = new double[]{0.6, 0, 1};
        else if (rejectBall.isScheduled()) driver = new double[]{1, 0.3, 0};
        else if (intakeIn.isScheduled()) driver = new double[]{0, 1, 0.6};
        else driver = dim(allianceColour());
        gamepad1.setLedColor(driver[0], driver[1], driver[2], LED_CONTINUOUS);
    }

    private double[] allianceColour() {
        return alliance == Alliance.RED ? new double[]{1, 0, 0} : new double[]{0, 0, 1};
    }

    private static double[] dim(double[] colour) {
        return new double[]{colour[0] * 0.3, colour[1] * 0.3, colour[2] * 0.3};
    }

    @Override
    public void stop() {
        Scheduler.reset();
        intake.stow();
        camera.stop();
    }

    private void showTelemetry() {
        status.addTelemetry(telemetryM);
        if (pollenLauncher.getHealth() != Flywheel.Health.OK) {
            telemetryM.addLine("Pollen launcher FAULT: " + pollenLauncher.faultMessage() + " (gunner triangle retries)");
        }
        if (nectarLauncher.getHealth() != Flywheel.Health.OK) {
            telemetryM.addLine("Nectar launcher FAULT: " + nectarLauncher.faultMessage() + " (gunner triangle retries)");
        }
        telemetryM.addData("Alliance", alliance);
        telemetryM.addData("Driver", collectCommand != null && collectCommand.isScheduled() ? "COLLECTING"
                : rejectBall.isScheduled() ? "REJECTING" : intakeIn.isScheduled() ? "INTAKE IN" : "DRIVING");
        telemetryM.addData("Gunner", aim != null && aim.isLocked() ? "AIM LOCKED" : aim != null && aim.isScheduled() ? "AIMING" : "IDLE");
        if (aim != null && aim.isScheduled()) {
            double error = Math.toDegrees(Angle.normalizeSigned(movingShot.heading() - follower.pose().heading()));
            telemetryM.addData("Aim", String.format("%s, %.1f deg off, %.2f rad/s",
                    hiveAim.isFromVision() ? "camera" : "odometry", error, follower.twist().omega));
            telemetryM.addData("Moving Shot", !MovingShot.enabled ? "OFF"
                    : String.format("%.2f m/s, %.0f%% chance, %s", movingShot.speed(), 100 * movingShot.chance(),
                            movingShot.isReady() ? "ok" : "waiting (slow down, stop or keep steady)"));
        }
        telemetryM.addData("Pollen Launch", launchState(pollenLaunch));
        telemetryM.addData("Nectar Launch", launchState(nectarLaunch));
        telemetryM.addData("Fire All", fireAll.isScheduled() ? "FIRING (" + fireAll.feeds() + " fed)" : "OFF");
        telemetryM.addData("Camera", camera.getMode() + (camera.isSettled() ? "" : " (moving)"));
        telemetryM.addData("Shot Distance", !readiness.isReady() ? "waiting"
                : hiveTarget != null ? "tags" : shotPoint != null ? "tags seen earlier" : "odometry");
        telemetryM.addData("Last Feedback", lastFeedback);
        telemetryM.addData("Shot Position", shotQuality);
        telemetryM.addData("Tags Seen", hiveTarget != null ? hiveTarget.tagCount : 0);
        if (collect != null) collect.addTelemetry(telemetryM);
        if (drive != null) drive.addTelemetry(telemetryM);
        telemetryM.addData("pollen.ready", pollenLauncher.isReady());
        telemetryM.addData("nectar.ready", nectarLauncher.isReady());
        telemetryM.update(telemetry);
    }

    private static String launchState(LaunchCommands.Launch launch) {
        return launch.isWaiting() ? "QUEUED" : launch.isScheduled() ? "FIRING" : "IDLE";
    }
}
