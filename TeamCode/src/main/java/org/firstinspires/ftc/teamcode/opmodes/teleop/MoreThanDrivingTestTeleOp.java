package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.drive.CollectAssist;
import org.firstinspires.ftc.teamcode.drive.StickCancel;
import org.firstinspires.ftc.teamcode.drive.TeleOpDrive;
import org.firstinspires.ftc.teamcode.flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.helpers.BulkCache;
import org.firstinspires.ftc.teamcode.helpers.FieldDrawing;
import org.firstinspires.ftc.teamcode.helpers.MatchState;
import org.firstinspires.ftc.teamcode.helpers.SystemStatus;
import org.firstinspires.ftc.teamcode.intake.Intake;
import org.firstinspires.ftc.teamcode.launch.ScoringPosition;
import org.firstinspires.ftc.teamcode.launch.Shooter;
import org.firstinspires.ftc.teamcode.launch.ShotQuality;
import org.firstinspires.ftc.teamcode.leds.Leds;
import org.firstinspires.ftc.teamcode.vision.Alliance;
import org.firstinspires.ftc.teamcode.vision.HiveTarget;

/**
 * Driving plus launching. Drive controls are TeleOpDrive's (heading lock, circle for
 * robot/field-centric, bumpers for slow and sprint), and:
 *
 * Square          Auto-aim at our HIVE until the right stick is turned
 * Cross           Collect the nearest Pollen or Nectar of ours (CollectAssist); press again, or let go
 *                 of the sticks and move one, to cancel
 * Triangle        Intake deploy / stow by hand, without the collect (cancels a collect that's running)
 * Right trigger   Feed a Pollen (only when its flywheel is at speed)
 * Left trigger    Feed a Nectar (only when its flywheel is at speed)
 *
 * The flywheels always run, at the RPM for the camera's distance to the CELL, or odometry's
 * when no tags are in view. The LEDs show how good the robot's position is for scoring.
 *
 * Any part whose devices are missing is disabled and listed on telemetry, and the rest carries on:
 * e.g. with no Limelight the flywheels and auto-aim go by odometry only.
 */
@TeleOp(name = "More Than Driving Test", group = "TeleOp")
@Configurable
public class MoreThanDrivingTestTeleOp extends OpMode {

    public static Pose startingPose = new Pose(72, 10.44, Math.toRadians(90));
    /** Which HIVE to aim at, and which way field-centric forward is. */
    public static Alliance alliance = Alliance.RED;
    /** Draw the robot on the Panels Field view. It is skipped anyway when no laptop is connected to Panels. */
    public static boolean drawOnField = true;

    private final SystemStatus status = new SystemStatus();
    private BulkCache bulkCache;
    private Follower follower;  // null (and drive too) when a drive device is missing
    private TeleOpDrive drive;
    private TelemetryManager telemetryM;

    private Shooter shooter;

    private Intake intake;
    private CollectAssist collect;  // null when the drive is disabled
    private final StickCancel stickCancel = new StickCancel();
    private boolean wasCollecting = false;
    /** An auto ran just before this, so its pose is kept up to date in case of a restart. */
    private boolean followsAuto = false;

    private Leds leds;
    private final ScoringPosition scoringPosition = new ScoringPosition();

    @Override
    public void init() {
        bulkCache = new BulkCache(hardwareMap);
        leds = new Leds(hardwareMap);  // shows yellow: ready to drive
        // Where the last auto finished, if one has just run; otherwise startingPose
        followsAuto = MatchState.hasRecentPose();
        String start = followsAuto ? MatchState.description() : "the default pose (no auto has just run)";
        follower = TeleOpDrive.createFollower(hardwareMap, MatchState.recentRestingPoseOr(hardwareMap, startingPose), status);
        drive = follower != null ? new TeleOpDrive(follower) : null;

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        // INIT comes between AUTO and TELEOP, when nothing may move: they're put in place at START
        shooter = Shooter.forTeleOp(hardwareMap, alliance);
        intake = Intake.forTeleOp(hardwareMap);
        collect = follower != null ? new CollectAssist(follower, shooter.camera, intake, shooter.poses) : null;

        shooter.check(status);
        status.check("Intake", intake.missingDevices());
        status.check("LEDs", leds.missingDevices());

        telemetry.addData("Status", "Initialized. Circle toggles robot/field-centric.");
        telemetry.addData("Start", start);
        status.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        bulkCache.clear();
        if (drive != null) {
            follower.update();  // where the robot is now: it may have moved since INIT
            drive.setAlliance(alliance);
            drive.start();
        }
        shooter.start();
        intake.allowDeploy();  // and stows it, if the auto left it out
    }

    @Override
    public void loop() {
        bulkCache.clear();

        if (follower != null) follower.update();
        Pose pose = follower != null ? follower.pose() : null;
        // Every loop, so the aim has the robot's recent poses when it starts
        shooter.update(alliance, pose);

        // How good this spot is for scoring both balls, shown on the LEDs (needs odometry)
        ShotQuality shotQuality = null;
        if (pose != null) {
            shotQuality = scoringPosition.update(alliance, pose.x(), pose.y());
            leds.setState(shotQuality.ledState);
            // Keeping the auto's alliance: this OpMode's is only set in Panels
            if (followsAuto) MatchState.saveFromTeleOp(MatchState.alliance(), pose);
        }
        leds.showLauncherFault(shooter.hasFault());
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
                    stickCancel.reset();
                }
            } else if (collect.isActive() && stickCancel.isCancelling(gamepad1)) {
                collect.cancel();
            }
            collect.update(shooter.camera.findBalls(), alliance);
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
                shooter.startAiming();
                drive.startAiming();
            }
            drive.update(gamepad1, shooter::heading);
        }

        shooter.setSpeeds(drive != null && drive.isAiming());

        // Only open a gate when its flywheel is at speed; presses while it isn't are ignored
        if (gamepad1.rightTriggerWasPressed() && shooter.pollen.isReady()) shooter.pollen.fire();
        if (gamepad1.leftTriggerWasPressed() && shooter.nectar.isReady()) shooter.nectar.fire();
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
        shooter.camera.stop();
    }

    private void showTelemetry(ShotQuality shotQuality) {
        status.addTelemetry(telemetryM);
        shooter.addFaults(telemetryM, "");
        telemetryM.addData("Alliance", alliance);
        telemetryM.addData("Intake", intake.getState());
        if (intake.isDeployed()) {
            telemetryM.addData("Intake RPM", intake.getRpm());
            telemetryM.addData("Intake Baseline RPM", intake.getBaselineRpm());
        }
        if (drive != null) {
            telemetryM.addData("Auto Aim", !drive.isAiming() ? "Off" : (shooter.aim.isFromVision() ? "Vision" : "Odometry"));
            telemetryM.addData("Shot Position", shotQuality);
            telemetryM.addData("Shot Chance (%)", 100 * scoringPosition.lastChance());
        }
        HiveTarget hiveTarget = shooter.target();
        telemetryM.addData("Tags Seen", hiveTarget != null ? hiveTarget.tagCount : 0);
        if (hiveTarget != null) {
            telemetryM.addData("Target CELL", hiveTarget.cell);
            telemetryM.addData("Target Distance (m)", hiveTarget.horizontalDistance());
            telemetryM.addData("Target Bearing", Math.toDegrees(hiveTarget.bearing()));
        }
        if (collect != null) collect.addTelemetry(telemetryM);
        if (drive != null) drive.addTelemetry(telemetryM);

        Flywheel nectar = shooter.nectar.flywheel, pollen = shooter.pollen.flywheel;
        telemetryM.addData("nectar.targetRPM", nectar.targetRPM());
        telemetryM.addData("nectar.filteredRPM", nectar.filteredRPM());
        telemetryM.addData("nectar.power", nectar.power());
        telemetryM.addData("nectar.ready", nectar.isReady());
        telemetryM.addData("pollen.targetRPM", pollen.targetRPM());
        telemetryM.addData("pollen.filteredRPM", pollen.filteredRPM());
        telemetryM.addData("pollen.power", pollen.power());
        telemetryM.addData("pollen.ready", pollen.isReady());
        telemetryM.update(telemetry);
    }
}
