package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

public class Tuning {
    // Tuners go here. All disabled (2026-12-07): uncomment a @Tuner to use that procedure.
    // @Tuner // disabled 2026-12-07: uncomment to show this procedure in Pedro's autotune OpMode
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    // @Tuner // disabled 2026-12-07: uncomment to show this procedure in Pedro's autotune OpMode
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    // @Tuner // disabled 2026-12-07: uncomment to show this procedure in Pedro's autotune OpMode
    public static Procedure foresightTuner() {
        return new ForesightTuner((hardwareMap) -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig), (hardwareMap) -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }

    // @Tuner // disabled 2026-12-07: uncomment to show this procedure in Pedro's autotune OpMode
    public static Procedure tests() {
        return new Tests(hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig), (hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig)), () -> new Foresight(Constants.foresightConfig));
    }
}