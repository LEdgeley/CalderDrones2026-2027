/*
 * Multi Limelight for FTC: https://github.com/LEdgeley/ftc-multi-limelight
 * Written by CalderDrones (FTC Team 21024) with AI assistance from Claude (Anthropic).
 * MIT licence: see the LICENSE file in that repository.
 */
package org.firstinspires.ftc.teamcode.multilimelight;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Example: read two Limelight 3A cameras at the same time.
 *
 * Before running this:
 *   1. Give each Limelight a different USB index (0 and 1) in its web interface. See docs/setup.md.
 *   2. Add both cameras to your robot configuration, named as below. See docs/setup.md.
 *
 * Each camera shows whether it is connected, its frame rate, and where its target is.
 */
@TeleOp(name = "Multi Limelight Example", group = "Vision")
public class MultiLimelightExample extends LinearOpMode {

    // These must match the names in your robot configuration.
    private static final String FRONT_NAME = "limelightFront";
    private static final String BACK_NAME = "limelightBack";

    @Override
    public void runOpMode() {
        // Step 1: wait for both cameras' network connections to be ready.
        // Usually they already are, because MultiLimelight starts when the app starts.
        telemetry.addLine("Waiting for 2 Limelights...");
        telemetry.update();
        boolean ready = MultiLimelight.waitForCameras(2, 30000);

        // Step 2: get each camera from the hardware map, exactly as you would with one camera.
        Limelight3A front = hardwareMap.get(Limelight3A.class, FRONT_NAME);
        Limelight3A back = hardwareMap.get(Limelight3A.class, BACK_NAME);

        // Step 3: choose a pipeline on each camera and start them.
        front.pipelineSwitch(0);
        back.pipelineSwitch(0);
        front.start();
        back.start();

        telemetry.addData("Limelights", MultiLimelight.getStatus());
        telemetry.addLine(ready ? "Both cameras ready. Press START."
                                : "Not all cameras are ready yet: see docs/troubleshooting.md");
        telemetry.update();
        waitForStart();

        // Step 4: use the results.
        while (opModeIsActive()) {
            telemetry.addData("Limelights", MultiLimelight.getStatus());
            showCamera(FRONT_NAME, front);
            showCamera(BACK_NAME, back);
            telemetry.update();
        }

        front.stop();
        back.stop();
    }

    /** Adds one camera's information to the telemetry. */
    private void showCamera(String name, Limelight3A camera) {
        telemetry.addLine();
        telemetry.addLine("== " + name + " ==");
        telemetry.addData("connected", camera.isConnected());

        LLStatus status = camera.getStatus();
        telemetry.addData("fps / pipeline", "%.0f / %d", status.getFps(), status.getPipelineIndex());

        LLResult result = camera.getLatestResult();
        if (result != null && result.isValid()) {
            telemetry.addData("target tx / ty (degrees)", "%.1f / %.1f", result.getTx(), result.getTy());
            telemetry.addData("age (ms)", result.getStaleness());
        } else {
            telemetry.addLine("no target");
        }
    }
}
