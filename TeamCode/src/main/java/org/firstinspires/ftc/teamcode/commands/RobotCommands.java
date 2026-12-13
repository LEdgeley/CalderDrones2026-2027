package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.BlockedBehavior;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.drive.CollectAssist;
import org.firstinspires.ftc.teamcode.intake.Intake;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;

import java.util.function.Consumer;

/** Auto-collect, the intake and the camera, as Ivy commands. */
public final class RobotCommands {
    private RobotCommands() {
    }

    /**
     * Auto-collect (CollectAssist), until it stops driving: picked up, reached, gave up, or cancelled.
     * The OpMode must still call collect.update() every loop. It suspends manual driving and the
     * manual intake, and ends a running auto-aim.
     */
    public static Command collect(CollectAssist collect, Consumer<EndCondition> onEnd) {
        return Command.build()
                .setStart(collect::start)
                .setDone(() -> !collect.isActive())
                .setEnd(end -> {
                    if (end == EndCondition.INTERRUPTED) collect.cancel();
                    onEnd.accept(end);
                })
                .requiring(Requirements.TRANSLATION, Requirements.HEADING, Requirements.CAMERA, Requirements.INTAKE)
                .setPriority(Requirements.DRIVER_ASSIST)
                .setInterruptedBehavior(InterruptedBehavior.END);
    }

    /**
     * The intake deployed and pulling in until cancelled, then stowed. Auto-collect suspends it, and
     * it carries on afterwards. Cancel it before scheduling rejectBall, or it would deploy the intake
     * again as soon as the reject has stowed it.
     */
    public static Command intakeIn(Intake intake) {
        return Command.build()
                .setStart(intake::deploy)
                .setExecute(() -> {
                    // After a suspension the intake may have been stowed or left rejecting
                    if (intake.getState() != Intake.State.DEPLOYED) intake.deploy();
                    intake.update();
                })
                .setEnd(end -> {
                    if (end != EndCondition.SUSPENDED) intake.stow();
                })
                .requiring(Requirements.INTAKE)
                .setPriority(Requirements.MANUAL)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND);
    }

    /**
     * Push a ball back out (e.g. when the robot is holding too many): the intake runs outwards for
     * Intake.rejectSeconds, then stows with the motor stopped. Cancelling it early also stows.
     */
    public static Command rejectBall(Intake intake) {
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    intake.reject();
                })
                .setDone(() -> timer.seconds() >= Intake.rejectSeconds)
                .setEnd(end -> intake.stow())
                .requiring(Requirements.INTAKE)
                .setPriority(Requirements.DRIVER_ASSIST)
                .setInterruptedBehavior(InterruptedBehavior.END)
                .setBlockedBehavior(BlockedBehavior.CANCEL);
    }

    /** Move the camera and wait for it to settle. Ends an auto-collect when raising it. */
    public static Command moveCamera(LimelightCamera camera, LimelightCamera.Mode mode) {
        return Command.build()
                .setStart(() -> camera.setMode(mode))
                .setDone(camera::isSettled)
                .requiring(Requirements.CAMERA)
                .setPriority(Requirements.OVERRIDE)
                .setInterruptedBehavior(InterruptedBehavior.END);
    }
}
