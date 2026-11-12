package org.firstinspires.ftc.teamcode.Modules;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.Supplier;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Module;
import org.firstinspires.ftc.teamcode.core.PID;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Drivetrain extends Module {
    private final Follower follower;
    private final Gamepad gamepad;
    private final double turnPower = 0.75;

    public Drivetrain(HardwareMap hardwareMap, Telemetry telemetry, Pose startPose, Gamepad gamepad) {
        super(hardwareMap, telemetry);
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        this.gamepad = gamepad;
    }

    @Override
    public void start() {
    }

    @Override
    public void stop() {
    }

    public Command manualDriving() {
        return Command.build()
                .setStart(() -> {
                })
                .setExecute(() -> {
                    follower.manual(-gamepad.right_stick_y, -gamepad.right_stick_x, turnPower * (gamepad.right_trigger - gamepad.left_trigger));
                    follower.update();
                })
                .setDone(() -> false)
                .requiring(follower)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND)
                .setConflictBehavior(ConflictBehavior.OVERRIDE)
                .setPriority(0);
    }

    public Command alignToTag(Supplier<Pose3D> cameraCalibration, Alliance alliance) {
        return Command.build()
                .setStart(() -> {
                })
                .setExecute(() -> {
                    Pose3D cameraPose = cameraCalibration == null ? null : cameraCalibration.get();
                    if (cameraPose != null) {
                        Position position = cameraPose.getPosition().toUnit(DistanceUnit.INCH);
                        // Convert standard FTC field coordinates to Pedro coordinates.
                        follower.setPose(new Pose(position.y + 72, 72 - position.x,
                                follower.pose().heading()));
                    }
                    switch (alliance) {
                        case RED:
                            if (follower.pose().y() > DrivetrainConfig.switchingY)
                                follower.hold(DrivetrainConfig.redHiveUpPose);
                            else
                                follower.hold(DrivetrainConfig.redHiveDownPose);
                            break;
                        case BLUE:
                            if (follower.pose().y() > DrivetrainConfig.switchingY)
                                follower.hold(DrivetrainConfig.blueHiveUpPose);
                            else
                                follower.hold(DrivetrainConfig.blueHiveDownPose);
                            break;
                        case NONE:
                            break;
                    }
                    follower.update();
                })
                .setDone(() -> false)
                .requiring(follower)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND)
                .setConflictBehavior(ConflictBehavior.OVERRIDE)
                .setPriority(0);
    }
}

@Configurable
class DrivetrainConfig {
    public static Pose blueHiveDownPose = new Pose(0, 0, Math.toRadians(90));
    public static Pose blueHiveUpPose = new Pose(0, 0, Math.toRadians(-90));
    public static Pose redHiveDownPose = new Pose(0, 0, Math.toRadians(90));
    public static Pose redHiveUpPose = new Pose(0, 0, Math.toRadians(-90));
    public static double switchingY = 72;
}
