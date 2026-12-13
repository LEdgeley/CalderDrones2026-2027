package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.helpers.MultiLimelightNetwork;

/*
 * Off-season test: read two Limelight 3As at once.
 *
 * Relies on MultiLimelightNetwork to bring up the second Limelight's interface, because the
 * stock Control Hub OS only sets up one USB-Ethernet interface. Not for competition use.
 *
 * Set the two names below to match your robot configuration.
 */
@TeleOp(name = "Two Limelight Test", group = "Vision")
public class TwoLimelightTest extends LinearOpMode {

    private static final String NAME_A = "Limelight_A";   // camera handing out 172.29.0.x
    private static final String NAME_B = "Limelight_B";   // camera handing out 172.29.1.x

    @Override
    public void runOpMode() {
        // Make sure every Limelight interface is up (normally already done at app start by MultiLimelightNetwork).
        telemetry.addLine("Checking Limelight interfaces...");
        telemetry.update();
        String network = MultiLimelightNetwork.ensure();

        Limelight3A llA = hardwareMap.get(Limelight3A.class, NAME_A);
        Limelight3A llB = hardwareMap.get(Limelight3A.class, NAME_B);

        llA.pipelineSwitch(0);
        llB.pipelineSwitch(0);
        llA.start();
        llB.start();

        telemetry.addData("Ethernet", network);
        telemetry.addLine("Both Limelights started. Press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            telemetry.addData("Ethernet", MultiLimelightNetwork.getStatus());
            report(NAME_A, llA);
            report(NAME_B, llB);
            telemetry.update();
        }

        llA.stop();
        llB.stop();
    }

    private void report(String name, Limelight3A ll) {
        LLStatus status = ll.getStatus();
        LLResult result = ll.getLatestResult();

        telemetry.addLine("== " + name + " ==");
        telemetry.addData("connected", ll.isConnected());
        telemetry.addData("fps / pipeline", "%.0f / %d", status.getFps(), status.getPipelineIndex());
        if (result != null && result.isValid()) {
            telemetry.addData("tx / ty", "%.2f / %.2f", result.getTx(), result.getTy());
            telemetry.addData("staleness (ms)", result.getStaleness());
        } else {
            telemetry.addLine("no valid target");
        }
    }
}
