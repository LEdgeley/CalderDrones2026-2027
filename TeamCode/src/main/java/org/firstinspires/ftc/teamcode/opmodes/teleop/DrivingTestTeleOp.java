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

/**
 * Driving test TeleOp: just the drive controls in TeleOpDrive (heading lock, robot/field-centric
 * toggle on circle, slow and sprint on the bumpers).
 */
@TeleOp(name = "Driving Test", group = "TeleOp")
@Configurable
public class DrivingTestTeleOp extends OpMode {

    public static Pose startingPose = new Pose(72, 72, 0);
    /** Draw the robot on the Panels Field view. It is skipped anyway when no laptop is connected to Panels. */
    public static boolean drawOnField = true;

    private final SystemStatus status = new SystemStatus();
    private BulkCache bulkCache;
    private Follower follower;  // null (and drive too) when a drive device is missing
    private TeleOpDrive drive;
    private TelemetryManager telemetryM;

    @Override
    public void init() {
        bulkCache = new BulkCache(hardwareMap);
        // Where the last auto finished, if one has run since the app started; otherwise startingPose
        follower = TeleOpDrive.createFollower(hardwareMap, MatchState.restingPoseOr(hardwareMap, startingPose), status);
        drive = follower != null ? new TeleOpDrive(follower) : null;

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        telemetry.addData("Status", "Initialized. Circle toggles robot/field-centric.");
        telemetry.addData("Start", MatchState.pose() != null ? "where the auto finished" : "the default pose (no auto has run)");
        status.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        if (drive != null) {
            follower.update();  // where the robot is now: it may have moved since INIT
            drive.start();
        }
    }

    @Override
    public void loop() {
        bulkCache.clear();
        if (drive != null) {
            follower.update();
            drive.update(gamepad1);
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
