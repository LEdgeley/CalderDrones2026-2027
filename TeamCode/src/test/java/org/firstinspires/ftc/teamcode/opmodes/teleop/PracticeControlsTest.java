package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.junit.Test;

/** The buttons that do two jobs when one gamepad has both drivers' controls. */
public class PracticeControlsTest {
    private final Gamepad gamepad = mock(Gamepad.class);
    private final PracticeControls controls = new PracticeControls(gamepad);

    @Test
    public void theBumpersCrawlAndSprintWithTheAimOff() {
        gamepad.right_bumper = true;
        controls.update(false);
        assertTrue(controls.sprintHeld());
        assertFalse(controls.fireAllPressed() || controls.fireAllHeld());
        gamepad.right_bumper = false;
        gamepad.left_bumper = true;
        controls.update(false);
        assertTrue(controls.crawlHeld());
        assertFalse(controls.shootAnywayHeld() || controls.sprintHeld());
    }

    @Test
    public void theBumpersAreTheGunnersWithTheAimOn() {
        gamepad.right_bumper = true;
        gamepad.left_bumper = true;
        controls.update(true);
        assertTrue(controls.fireAllPressed() && controls.fireAllHeld() && controls.shootAnywayHeld());
        assertFalse(controls.crawlHeld() || controls.sprintHeld());
        controls.update(true);
        assertFalse(controls.fireAllPressed());  // once a press
        assertTrue(controls.fireAllHeld());
    }

    @Test
    public void aBumperKeepsItsJobUntilItIsLetGo() {
        gamepad.right_bumper = true;
        controls.update(false);
        controls.update(true);  // the aim came on in the middle of a sprint
        assertTrue(controls.sprintHeld());
        assertFalse(controls.fireAllPressed() || controls.fireAllHeld());
        gamepad.right_bumper = false;
        controls.update(true);
        gamepad.right_bumper = true;
        controls.update(true);
        assertTrue(controls.fireAllPressed() && controls.fireAllHeld());
        controls.update(false);  // the aim was cancelled while firing
        assertTrue(controls.fireAllHeld());
        assertFalse(controls.sprintHeld());
    }

    @Test
    public void triangleBothCancelsAndRetriesOnOnePress() {
        when(gamepad.triangleWasPressed()).thenReturn(true, false);
        controls.update(false);
        assertTrue(controls.cancelEverythingPressed() && controls.retryLaunchersPressed());
        controls.update(false);
        assertFalse(controls.cancelEverythingPressed() || controls.retryLaunchersPressed());
    }
}
