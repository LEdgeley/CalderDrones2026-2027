package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.vision.Alliance;

/**
 * Red 2: starts with its back to the red wall, between the red wall's FLOWER and the red LOADING ZONE, and works
 * the red scoring-side quarter: across short of the rear wall's FLOWER, then down through the red LOADING
 * ZONE (its NECTAR), shooting at the scoring-side CELL.
 */
@Autonomous(name = "SIM Red 2 Looping Auto", group = "Sim")
public class Red2LoopingAuto extends LoopingAuto {

    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Pose startPose() {
        return poseFactory.of(10.4, 72, 0);
    }

    @Override
    protected Pose shootingSpot() {
        return poseFactory.of(40, 118, 90);
    }

    @Override
    protected Pose[] collectingLoop() {
        return new Pose[] {
                poseFactory.of(24, 124, 180),
                // Straight down the LOADING ZONE, 1.7 in off the wall: the human player puts its NECTAR along x = 9.9,
                // and the intake reaches 5.9 in either side of the robot's middle
                poseFactory.of(14.5, 116, 270),
                poseFactory.of(14.5, 98, 270),
                poseFactory.of(28, 90, 0),
        };
    }

    @Override
    protected Pose flowerPose() {
        return poseFactory.of(48.6, 131.2, 90);  // the FLOWER on the scoring wall
    }

    @Override
    protected boolean waitsForPartner() {
        return true;
    }
}
