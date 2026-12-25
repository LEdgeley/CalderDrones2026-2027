package org.firstinspires.ftc.teamcode.drive;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Whether the driver has moved a stick to cancel an auto-collect. The driver is often still pushing a
 * stick when they start one, so the sticks are ignored until they have been let go once.
 */
@Configurable
public class StickCancel {
    /** A stick moved further than this cancels... */
    public static double cancelAbove = 0.2;
    /** ...once they have all been within this of the centre since the collect started. */
    public static double centredBelow = 0.1;

    private boolean centred = false;

    /** Call when a collect starts. */
    public void reset() {
        centred = false;
    }

    /** Call every loop during a collect: true when the driver has moved a stick to cancel it. */
    public boolean isCancelling(Gamepad gamepad) {
        double furthest = Math.max(Math.abs(gamepad.right_stick_x),
                Math.max(Math.abs(gamepad.left_stick_x), Math.abs(gamepad.left_stick_y)));
        if (furthest < centredBelow) centred = true;
        return centred && furthest > cancelAbove;
    }
}
