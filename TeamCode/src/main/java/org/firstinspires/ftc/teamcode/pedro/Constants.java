package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FLM");
        c.frontRightName.set("FRM");
        c.backLeftName.set("RLM");
        c.backRightName.set("RRM");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // Forward pod: 123 mm left of the robot's tracking center.
        c.xPodOffset.set(DistanceUnit.INCH.fromMm(123));
        // Strafe pod: 82 mm behind the robot's tracking center.
        c.yPodOffset.set(DistanceUnit.INCH.fromMm(-82));
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2623959653212893);
                Controller secondaryTranslationalForward = Controller.proportional(0.09694829783689314);
                Controller primaryTranslationalLateral = Controller.proportional(0.36873604353121137);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1362381152762377);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.016276135358066893));
                c.brake.set(Controller.proportionalFeedforward(0.013834715054356858));

                c.headingFeedback.set(Controller.proportional(4.565044075754544));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04313591187568037, 0.007577944087896054));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07113251227661849, 0.05691159411391008));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014500000401475644, 0.0013226688693890741));

                c.maxAchievableForwardVelocity.set(64.19562666451789);
                c.maxAchievableStrafeVelocity.set(52.58086508897494);
                c.naturalForwardDeceleration.set(39.15688643128628);
                c.naturalStrafeDeceleration.set(68.9797700854734);
            }
    );
}