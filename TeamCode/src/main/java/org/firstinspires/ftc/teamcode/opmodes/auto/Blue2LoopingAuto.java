package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.vision.Alliance;

/**
 * Blue 2: starts with its back to the blue wall, between the blue LOADING ZONE and the blue wall's FLOWER, and works
 * the blue audience-side quarter: across short of the audience wall's FLOWER, then up through the blue LOADING
 * ZONE (its NECTAR), shooting at the audience-side CELL.
 */
@Autonomous(name = "SIM Blue 2 Looping Auto", group = "Sim")
public class Blue2LoopingAuto extends LoopingAuto {

    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected Pose startPose() {
        return poseFactory.of(133.6, 72, 180);
    }

    @Override
    protected Pose shootingSpot() {
        return poseFactory.of(104, 26, 270);
    }

    @Override
    protected Pose[] collectingLoop() {
        return new Pose[] {
                poseFactory.of(120, 20, 0),
                // Straight up the LOADING ZONE, 1.7 in off the wall: the human player puts its NECTAR along x = 134.1,
                // and the intake reaches 5.9 in either side of the robot's middle
                poseFactory.of(129.5, 28, 90),
                poseFactory.of(129.5, 46, 90),
                poseFactory.of(116, 54, 180),
        };
    }

    @Override
    protected Pose flowerPose() {
        return poseFactory.of(95.4, 12.8, 270);  // the FLOWER on the audience wall
    }

    @Override
    protected boolean waitsForPartner() {
        return true;
    }
}
