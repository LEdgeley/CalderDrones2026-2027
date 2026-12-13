package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.kiwi.Kiwi;
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.KiwiTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/**
 * The Pedro Pathing tuners for this robot. Each method marked @Tuner appears in Pedro's tuning
 * menu (not in the Driver Station's OpMode list):
 *   Kiwi Tuner       finds which way each drive motor turns
 *   Pinpoint Tuner   finds the odometry pods' offsets and directions
 *   Foresight Tuner  finds the gains for Foresight, Pedro's drive controller
 *   Tests            drives test moves with the tuned values
 * Copy each tuner's results into Constants.java.
 *
 * The other tuners in pedro/procedures (OTOS, OctoQuad, three-wheel, two-wheel, mecanum) come
 * with Pedro's Quickstart and are for other drivetrains and localizers. They aren't listed here,
 * so they don't appear in the menu.
 */
public class Tuning {

    @Tuner
    public static Procedure kiwiTuner() {
        return new KiwiTuner();
    }

    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                hardwareMap -> new Kiwi(hardwareMap, Constants.drivetrainConfig));
    }

    @Tuner
    public static Procedure tests() {
        return new Tests(
                hardwareMap -> new Kiwi(hardwareMap, Constants.drivetrainConfig),
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                () -> new Foresight(Constants.foresightConfig));
    }
}
