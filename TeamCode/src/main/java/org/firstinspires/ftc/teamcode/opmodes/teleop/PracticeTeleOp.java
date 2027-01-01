package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Competition TeleOp for one driver, with everything on gamepad 1: for practising alone, on the robot or in the
 * simulator. It is Competition TeleOp, with the same settings and rules, and only the buttons differ:
 *
 *   Left stick       Drive                       Right stick  Turn (cancels the aim)
 *   Square           Auto-aim on/off             Cross        Auto-collect (again, or a stick, cancels)
 *   R2 / L2          Launch Pollen / Nectar: queued until ready (again queues another)
 *   L1 / R1 held     Crawl / sprint. While auto-aim is on: shoot even if the camera can't confirm that
 *                    the CELL is up / fire everything
 *   D-pad left       Intake deploy/stow          D-pad right  Reject a ball, then stow
 *   D-pad up / down  Camera to shooting / collecting
 *   Circle           Field- / robot-centric      Options held Re-zero the field heading
 *   Triangle         Cancel everything, and retry a launcher with a fault
 *
 * During INIT it's as Competition TeleOp: d-pad left / right picks red / blue, and triangle the starting pose.
 */
@TeleOp(name = "Practice TeleOp", group = "TeleOp")
public class PracticeTeleOp extends CompetitionTeleOp {
    @Override
    CompetitionControls createControls() {
        return new PracticeControls(gamepad1);
    }

    @Override
    Gamepad gunnerGamepad() {
        return gamepad1;
    }
}
