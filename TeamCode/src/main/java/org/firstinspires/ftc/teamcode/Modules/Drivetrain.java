package org.firstinspires.ftc.teamcode.Modules;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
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
        follower.stop();
        follower.drivetrain.stop();
    }

    public void update() {
        follower.update();
    }

    // Drive directly to the target and keep holding it after the command completes.
    // The autonomous loop must continue calling update(), including while shooting.
    public Command goTo(Pose target, double positionTolerance, double headingTolerance) {
        return Command.build()
                .setStart(() -> follower.hold(target))
                .setDone(() -> isAtPose(target, positionTolerance, headingTolerance))
                .requiring(follower);
    }

    // Accepts paths exported by the Pedro visualizer, including curves and heading interpolation.
    public Command follow(Path path, double positionTolerance, double headingTolerance) {
        Pose target = path.endPose();
        return Command.build()
                .setStart(() -> {
                    follower.holdEnd.set(true);
                    follower.follow(path);
                })
                .setDone(() -> follower.atParametricEnd()
                        && isAtPose(target, positionTolerance, headingTolerance))
                .setEnd(condition -> {
                    if (condition == EndCondition.NATURALLY) {
                        follower.hold(target);
                    } else {
                        stop();
                    }
                })
                .requiring(follower);
    }

    private boolean isAtPose(Pose target, double positionTolerance, double headingTolerance) {
        Pose current = follower.pose();
        double headingError = target.heading() - current.heading();
        headingError = Math.atan2(Math.sin(headingError), Math.cos(headingError));
        return Math.hypot(target.x() - current.x(), target.y() - current.y())
                <= positionTolerance && Math.abs(headingError) <= headingTolerance;
    }

    public Command manualDriving() {
        return Command.build()
                .setStart(() -> {
                })
                .setExecute(() -> {
                    follower.manual(-gamepad.left_stick_y, -gamepad.left_stick_x, -turnPower * (gamepad.right_trigger - gamepad.left_trigger));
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
    public void setPowerForward(double powerForward){
        follower.manual(powerForward,0,0);
        follower.update();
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
