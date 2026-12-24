package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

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
 * Driving plus launching. Drive controls are TeleOpDrive's (heading lock, circle for
 * robot/field-centric, bumpers for slow and sprint), and:
 *
 * Square          Auto-aim at our HIVE until the right stick is turned
 * Cross           Collect the nearest Pollen or Nectar of ours (CollectAssist); press again, or move
 *                 a stick, to cancel
 * Triangle        Intake deploy / stow by hand, without the collect (cancels a collect that's running)
 * Right trigger   Feed a Pollen (only when its flywheel is at speed)
 * Left trigger    Feed a Nectar (only when its flywheel is at speed)
 *
 * The flywheels always run, at the RPM for the camera's distance to the CELL, or the default speed
 * when no tags are in view. The LEDs show how good the robot's position is for scoring.
 *
 * Any part whose devices are missing is disabled and listed on telemetry, and the rest carries on:
 * e.g. with no Limelight the flywheels use the default speed and auto-aim uses odometry only.
 */
@TeleOp(name = "More Than Driving Test", group = "TeleOp")
@Configurable
public class MoreThanDrivingTestTeleOp extends OpMode {

    public static Pose startingPose = new Pose(72, 10.44, Math.toRadians(90));
    /** Which HIVE to aim at. */
    public static Alliance alliance = Alliance.RED;
    /** Draw the robot on the Panels Field view. It is skipped anyway when no laptop is connected to Panels. */
    public static boolean drawOnField = true;

    /** While a launcher has a fault, the LEDs flash LAUNCHER_FAULT this often, for FAULT_FLASH_SECONDS. */
    private static final double FAULT_FLASH_INTERVAL_SECONDS = 2.0;
    private static final double FAULT_FLASH_SECONDS = 0.3;

    private final SystemStatus status = new SystemStatus();
    private BulkCache bulkCache;
    private Follower follower;  // null (and drive too) when a drive device is missing
    private TeleOpDrive drive;
    private TelemetryManager telemetryM;

    private Flywheel pollenLauncher;
    private Flywheel nectarLauncher;
    // RPM against distance for each launcher, worked out with the flight model at INIT
    private RpmTable pollenRpmTable;
    private RpmTable nectarRpmTable;
    private Gates gates;

    private LimelightCamera camera;
    private HiveTarget hiveTarget;
    private final HiveAim hiveAim = new HiveAim();

    private Intake intake;
    private CollectAssist collect;  // null when the drive is disabled
    private boolean wasCollecting = false;

    private Leds leds;
    private final ElapsedTime faultFlashTimer = new ElapsedTime();
    private final ScoringPosition scoringPosition = new ScoringPosition();

    @Override
    public void init() {
        bulkCache = new BulkCache(hardwareMap);
        leds = new Leds(hardwareMap);  // shows yellow: ready to drive
        // Where the last auto finished, if one has run since the app started; otherwise startingPose
        follower = TeleOpDrive.createFollower(hardwareMap, MatchState.restingPoseOr(hardwareMap, startingPose), status);
        drive = follower != null ? new TeleOpDrive(follower) : null;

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

        // Takes about a second on the Control Hub
        pollenRpmTable = new RpmTable(LaunchModel.Launcher.POLLEN);
        nectarRpmTable = new RpmTable(LaunchModel.Launcher.NECTAR);

        telemetry.addData("Status", "Initialized. Circle toggles robot/field-centric.");
        telemetry.addData("Start", MatchState.pose() != null ? "where the auto finished" : "the default pose (no auto has run)");
        status.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        bulkCache.clear();
        if (drive != null) {
            follower.update();  // where the robot is now: it may have moved since INIT
            drive.start();
        }
        nectarLauncher.reset();
        pollenLauncher.reset();
        intake.allowDeploy();  // the intake stays stowed through INIT
    }

    @Override
    public void loop() {
        bulkCache.clear();

        camera.setAlliance(alliance);
        hiveTarget = camera.findTarget();

        gates.update();

        // How good this spot is for scoring both balls, shown on the LEDs (needs odometry)
        ShotQuality shotQuality = null;
        if (follower != null) {
            follower.update();
            shotQuality = scoringPosition.update(alliance, follower.pose().x(), follower.pose().y());
            leds.setState(shotQuality.ledState);
        }
        if (hasLauncherFault() && faultFlashTimer.seconds() > FAULT_FLASH_INTERVAL_SECONDS) {
            leds.flash(RobotState.LAUNCHER_FAULT, FAULT_FLASH_SECONDS);
            faultFlashTimer.reset();
        }
        leds.update();

        // Triangle deploys or stows the intake by hand. During a collect (or the moment it runs the intake on
        // after one) it first cancels the collect, which puts the intake back as the collect found it.
        if (gamepad1.triangleWasPressed()) {
            if (collect != null && collect.getState() != CollectAssist.State.IDLE) collect.cancel();
            if (intake.isDeployed()) intake.stow(); else intake.deploy();
        }

        // Cross collects the nearest ball of ours; cross again or moving a stick cancels. A collect deploys the
        // intake itself, and at the end stows it again unless it was already deployed by hand.
        if (collect != null) {
            if (gamepad1.crossWasPressed()) {
                if (collect.isActive()) {
                    collect.cancel();
                } else {
                    collect.start();
                }
            } else if (collect.isActive() && sticksMoved()) {
                collect.cancel();
            }
            collect.update(camera.findBalls(), alliance);
        }
        boolean collecting = collect != null && collect.isActive();
        if (!collecting) intake.update();  // the collect updates it itself; does nothing while stowed

        // The gamepad remembers a press until it's read, so read both buttons during a collect too:
        // otherwise a press then would start the aim or switch the drive mode when the collect ends
        boolean aimPressed = gamepad1.squareWasPressed();
        if (collecting) gamepad1.circleWasPressed();

        if (drive != null && !collecting) {
            // After a collect, hold the heading it left the robot at
            if (wasCollecting) drive.start();
            if (aimPressed) {
                hiveAim.reset();
                drive.startAiming();
            }
        }
        // Every loop, so it has the robot's recent poses when an aim starts
        double aimHeading = follower != null ? hiveAim.update(alliance, hiveTarget, follower.pose()) : 0.0;
        if (drive != null && !collecting) {
            drive.update(gamepad1, () -> aimHeading);
        }

        // Flywheel speeds from the distance to the CELL: the camera's, or odometry's without it. After
        // the aim is updated, as both go by the same point.
        Pose pose = follower != null ? follower.pose() : null;
        double[] shotPoint = hiveAim.shotPoint(drive != null && drive.isAiming());
        nectarLauncher.runToRPM(nectarRpmTable.rpmFor(shotPoint, hiveTarget, alliance, pose));
        pollenLauncher.runToRPM(pollenRpmTable.rpmFor(shotPoint, hiveTarget, alliance, pose));

        // Only open a gate when its flywheel is at speed; presses while it isn't are ignored
        if (gamepad1.rightTriggerWasPressed() && pollenLauncher.isReady()) {
            gates.feedPollen();
            pollenLauncher.shotFired();
        }
        if (gamepad1.leftTriggerWasPressed() && nectarLauncher.isReady()) {
            gates.feedNectar();
            nectarLauncher.shotFired();
        }
        wasCollecting = collecting;
        if (drawOnField) FieldDrawing.draw(follower);

        // Telemetry is only built when Panels is due to send it, to keep the loop fast
        if (telemetryM.getShouldUpdateLines()) {
            showTelemetry(shotQuality);
        }
    }

    @Override
    public void stop() {
        intake.stow();
        camera.stop();
    }

    private boolean sticksMoved() {
        return Math.abs(gamepad1.left_stick_x) > 0.2 || Math.abs(gamepad1.left_stick_y) > 0.2
                || Math.abs(gamepad1.right_stick_x) > 0.2;
    }

    private boolean hasLauncherFault() {
        return pollenLauncher.getHealth() != Flywheel.Health.OK || nectarLauncher.getHealth() != Flywheel.Health.OK;
    }

    private void showTelemetry(ShotQuality shotQuality) {
        status.addTelemetry(telemetryM);
        if (pollenLauncher.getHealth() != Flywheel.Health.OK) {
            telemetryM.addLine("Pollen launcher FAULT: " + pollenLauncher.faultMessage());
        }
        if (nectarLauncher.getHealth() != Flywheel.Health.OK) {
            telemetryM.addLine("Nectar launcher FAULT: " + nectarLauncher.faultMessage());
        }
        telemetryM.addData("Alliance", alliance);
        telemetryM.addData("Intake", intake.getState());
        if (intake.isDeployed()) {
            telemetryM.addData("Intake RPM", intake.getRpm());
            telemetryM.addData("Intake Baseline RPM", intake.getBaselineRpm());
        }
        if (drive != null) {
            telemetryM.addData("Auto Aim", !drive.isAiming() ? "Off" : (hiveAim.isFromVision() ? "Vision" : "Odometry"));
            telemetryM.addData("Shot Position", shotQuality);
            telemetryM.addData("Shot Chance (%)", 100 * scoringPosition.lastChance());
        }
        telemetryM.addData("Tags Seen", hiveTarget != null ? hiveTarget.tagCount : 0);
        if (hiveTarget != null) {
            telemetryM.addData("Target CELL", hiveTarget.cell);
            telemetryM.addData("Target Distance (m)", hiveTarget.horizontalDistance());
            telemetryM.addData("Target Bearing", Math.toDegrees(hiveTarget.bearing()));
        }
        if (collect != null) collect.addTelemetry(telemetryM);
        if (drive != null) drive.addTelemetry(telemetryM);

        telemetryM.addData("nectar.targetRPM", nectarLauncher.targetRPM());
        telemetryM.addData("nectar.filteredRPM", nectarLauncher.filteredRPM());
        telemetryM.addData("nectar.power", nectarLauncher.power());
        telemetryM.addData("nectar.ready", nectarLauncher.isReady());
        telemetryM.addData("pollen.targetRPM", pollenLauncher.targetRPM());
        telemetryM.addData("pollen.filteredRPM", pollenLauncher.filteredRPM());
        telemetryM.addData("pollen.power", pollenLauncher.power());
        telemetryM.addData("pollen.ready", pollenLauncher.isReady());
        telemetryM.update(telemetry);
    }
}
