package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.drive.TeleOpDrive;
import org.firstinspires.ftc.teamcode.helpers.BulkCache;
import org.firstinspires.ftc.teamcode.helpers.FieldDrawing;
import org.firstinspires.ftc.teamcode.helpers.MatchState;
import org.firstinspires.ftc.teamcode.helpers.SystemStatus;
import org.firstinspires.ftc.teamcode.vision.Alliance;

/**
 * Driving test TeleOp: just the drive controls in TeleOpDrive (heading lock, robot/field-centric
 * toggle on circle, slow and sprint on the bumpers).
 */
@TeleOp(name = "Driving Test", group = "TeleOp")
@Configurable
public class DrivingTestTeleOp extends OpMode {

    public static Pose startingPose = new Pose(72, 72, 0);
    /** Which way field-centric forward is. If an auto has run, its alliance is used instead. */
    public static Alliance alliance = Alliance.RED;
    /** Draw the robot on the Panels Field view. It is skipped anyway when no laptop is connected to Panels. */
    public static boolean drawOnField = true;

    private final SystemStatus status = new SystemStatus();
    private BulkCache bulkCache;
    private Follower follower;  // null (and drive too) when a drive device is missing
    private TeleOpDrive drive;
    private TelemetryManager telemetryM;
    /** An auto ran just before this, so its pose is kept up to date in case of a restart. */
    private boolean followsAuto = false;

    @Override
    public void init() {
        bulkCache = new BulkCache(hardwareMap);
        // Where the last auto finished, if one has just run; otherwise startingPose
        followsAuto = MatchState.hasRecentPose();
        String start = followsAuto ? MatchState.description() : "the default pose (no auto has just run)";
        follower = TeleOpDrive.createFollower(hardwareMap, MatchState.recentRestingPoseOr(hardwareMap, startingPose), status);
        drive = follower != null ? new TeleOpDrive(follower) : null;

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        telemetry.addData("Status", "Initialized. Circle toggles robot/field-centric.");
        telemetry.addData("Start", start);
        status.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        if (drive != null) {
            follower.update();  // where the robot is now: it may have moved since INIT
            drive.setAlliance(currentAlliance());
            drive.start();
        }
    }

    private static Alliance currentAlliance() {
        return MatchState.alliance() != null ? MatchState.alliance() : alliance;
    }

    @Override
    public void loop() {
        bulkCache.clear();
        if (drive != null) {
            follower.update();
            drive.update(gamepad1);
            if (followsAuto) MatchState.saveFromTeleOp(currentAlliance(), follower.pose());
        }
        if (drawOnField) FieldDrawing.draw(follower);

        // Telemetry is only built when Panels is due to send it, to keep the loop fast
        if (telemetryM.getShouldUpdateLines()) {
            status.addTelemetry(telemetryM);
            if (drive != null) drive.addTelemetry(telemetryM);
            telemetryM.update(telemetry);
        }
    }
}
