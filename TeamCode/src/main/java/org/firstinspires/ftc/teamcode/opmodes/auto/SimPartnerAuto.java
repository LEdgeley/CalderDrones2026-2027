package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.vision.Alliance;

import java.util.ArrayList;
import java.util.List;

/**
 * A simple red alliance partner for the sim's auto tests: as much or as little as many teams' autos do. It can shoot
 * its preloads into the audience CELL, empty FLOWERS and park, each by the settings below, and does nothing it isn't
 * asked to. It never shoots a second time. For a partner as capable as ours, the tests run Improved Auto on it instead.
 */
@Autonomous(name = "SIM Partner Auto", group = "Sim")
@Configurable
public class SimPartnerAuto extends LoopingAuto {
    public static PartnerPlan.Start start = PartnerPlan.Start.RED_WALL_AUDIENCE_END;
    /** How many of its four preloads it shoots, into the raised CELL straight away. Three or four tip it. */
    public static int shots = 0;
    public static PartnerPlan.Flowers flowers = PartnerPlan.Flowers.NONE;
    public static PartnerPlan.Park park = PartnerPlan.Park.NO;
    /** When it sets off to park, unless it's still busy. */
    public static double leaveToParkSeconds = 22;

    private static final Pose AUDIENCE_END = poseFactory.of(17, 97, 0), SCORING_END = poseFactory.of(17, 117, 0);

    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Pose startPose() {
        return start.pose;
    }

    @Override
    protected Pose shootingSpot() {
        return poseFactory.of(40, 26, 90);
    }

    @Override
    public Command autoRoutine() {
        double startNanos = System.nanoTime();
        List<Command> steps = new ArrayList<>();
        if (shots > 0) {
            steps.add(driveLinearTo(shootingSpot()));
            steps.add(shoot(shots));
        }
        if (flowers != PartnerPlan.Flowers.NONE) steps.add(instant(intake::deploy));
        if (flowers == PartnerPlan.Flowers.RED_WALL || flowers == PartnerPlan.Flowers.BOTH) {
            steps.add(collectFlower(ImprovedAuto.RED_WALL_FLOWER));
        }
        if (flowers == PartnerPlan.Flowers.SCORING_WALL || flowers == PartnerPlan.Flowers.BOTH) {
            steps.add(collectFlower(ImprovedAuto.SCORING_WALL_FLOWER));
        }
        steps.add(instant(intake::stow));
        if (park != PartnerPlan.Park.NO) {
            steps.add(waitUntil(() -> (System.nanoTime() - startNanos) * 1e-9 > leaveToParkSeconds));
            steps.add(driveLinearTo(park == PartnerPlan.Park.AUDIENCE_END ? AUDIENCE_END : SCORING_END));
        }
        return sequential(steps.toArray(new Command[0]));
    }

    // It doesn't loop
    @Override
    protected Pose[] collectingLoop() {
        return new Pose[0];
    }

    @Override
    protected Pose flowerPose() {
        return ImprovedAuto.RED_WALL_FLOWER;
    }
}
