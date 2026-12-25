package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Which button does what in Competition TeleOp: gamepad 1 is the driver, gamepad 2 the gunner. The sticks,
 * circle and Options are always gamepad 1's, so they aren't here. Each ...Pressed() clears the press it
 * reports, so ask once a loop.
 */
class CompetitionControls {
    private final Gamepad driver, gunner;

    CompetitionControls(Gamepad driver, Gamepad gunner) {
        this.driver = driver;
        this.gunner = gunner;
    }

    /** Call at the start of every loop, before any of the others. */
    void update(boolean aiming) {}

    // Driver

    boolean crawlHeld() { return driver.left_bumper; }
    boolean sprintHeld() { return driver.right_bumper; }
    boolean collectPressed() { return driver.crossWasPressed(); }
    boolean intakePressed() { return driver.rightTriggerWasPressed(); }
    boolean rejectPressed() { return driver.leftTriggerWasPressed(); }
    boolean cancelEverythingPressed() { return driver.triangleWasPressed(); }

    // Gunner

    boolean launchPollenPressed() { return gunner.rightTriggerWasPressed(); }
    boolean launchNectarPressed() { return gunner.leftTriggerWasPressed(); }
    boolean fireAllPressed() { return gunner.rightBumperWasPressed(); }
    boolean fireAllHeld() { return gunner.right_bumper; }
    boolean shootAnywayHeld() { return gunner.left_bumper; }
    boolean aimPressed() { return gunner.squareWasPressed(); }
    boolean cameraUpPressed() { return gunner.dpadUpWasPressed(); }
    boolean cameraDownPressed() { return gunner.dpadDownWasPressed(); }
    boolean retryLaunchersPressed() { return gunner.triangleWasPressed(); }
}
