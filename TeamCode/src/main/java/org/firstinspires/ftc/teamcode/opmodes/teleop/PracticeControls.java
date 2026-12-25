package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Both of Competition TeleOp's drivers on one gamepad (see PracticeTeleOp for the buttons). The bumpers are the
 * gunner's while auto-aim is on and the driver's otherwise. Each keeps the job it had when it was pressed until
 * it's let go, so turning the aim on in the middle of a sprint doesn't fire everything.
 */
class PracticeControls extends CompetitionControls {
    private final Gamepad gamepad;
    private boolean leftWasDown, rightWasDown;
    private boolean leftIsGunners, rightIsGunners;
    private boolean fireAllPressed, trianglePressed;

    PracticeControls(Gamepad gamepad) {
        super(gamepad, gamepad);
        this.gamepad = gamepad;
    }

    @Override
    void update(boolean aiming) {
        if (!gamepad.left_bumper) leftIsGunners = false;
        else if (!leftWasDown) leftIsGunners = aiming;
        if (!gamepad.right_bumper) rightIsGunners = false;
        else if (!rightWasDown) rightIsGunners = aiming;
        fireAllPressed = rightIsGunners && !rightWasDown;
        leftWasDown = gamepad.left_bumper;
        rightWasDown = gamepad.right_bumper;
        // Triangle does two things, and asking clears the press
        trianglePressed = gamepad.triangleWasPressed();
    }

    @Override boolean crawlHeld() { return gamepad.left_bumper && !leftIsGunners; }
    @Override boolean sprintHeld() { return gamepad.right_bumper && !rightIsGunners; }
    @Override boolean shootAnywayHeld() { return leftIsGunners; }
    @Override boolean fireAllPressed() { return fireAllPressed; }
    @Override boolean fireAllHeld() { return rightIsGunners; }

    // The triggers launch, so the intake is on the d-pad
    @Override boolean intakePressed() { return gamepad.dpadLeftWasPressed(); }
    @Override boolean rejectPressed() { return gamepad.dpadRightWasPressed(); }

    @Override boolean cancelEverythingPressed() { return trianglePressed; }
    @Override boolean retryLaunchersPressed() { return trianglePressed; }
}
