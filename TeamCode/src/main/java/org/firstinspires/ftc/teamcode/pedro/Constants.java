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
        c.xPodOffset.set(-3.119595445047213);
        c.yPodOffset.set(-1.4558715519942638);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2057327012963986);
                Controller secondaryTranslationalForward = Controller.proportional(0.07601273584999581);
                Controller primaryTranslationalLateral = Controller.proportional(0.25101218299633254);
                Controller secondaryTranslationalLateral = Controller.proportional(0.09274229444808753);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.015140949136395038));
                c.brake.set(Controller.proportionalFeedforward(0.012869806765935783));

                c.headingFeedback.set(Controller.proportional(3.3099414320553193));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04355545329583088, 0.004778767906240535));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06996887091827025, 0.05913390455300729));
                c.quadraticBrakeCoefficients.set(Matrix.diag(9.723568881374751E-4, 0.0010741726752697116));

                c.maxAchievableForwardVelocity.set(68.48431490262814);
                c.maxAchievableStrafeVelocity.set(56.82368502110735);
                c.naturalForwardDeceleration.set(39.59632778509754);
                c.naturalStrafeDeceleration.set(70.60271712774275);
            }
    );
}