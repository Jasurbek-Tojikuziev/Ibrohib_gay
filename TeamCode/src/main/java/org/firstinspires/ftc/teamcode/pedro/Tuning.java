package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/** Pedro 3 tuners. Run them in this order. */
public class Tuning {
    @Tuner(name = "1 Mecanum")
    public static Procedure mecanum() {
        return new MecanumTuner();
    }

    @Tuner(name = "2 Pinpoint")
    public static Procedure pinpoint() {
        return new PinpointTuner(Constants::createDrivetrain);
    }

    @Tuner(name = "3 Foresight")
    public static Procedure foresight() {
        return new ForesightTuner(Constants::createLocalizer, Constants::createDrivetrain);
    }

    @Tuner(name = "4 Tests")
    public static Procedure tests() {
        return new Tests(Constants::createDrivetrain, Constants::createLocalizer,
                () -> new Foresight(Constants.foresightConfig));
    }
}
