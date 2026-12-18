package org.firstinspires.ftc.teamcode.opModes.universal;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.teleOp;

@Configurable
@TeleOp(name = "Teleop", group = "Teleop")
public class universalTeleop extends teleOp {
    private static final PoseFactory poses = PoseFactory.degrees();
    // Pedro field inches. Factory inputs are degrees; headings displayed in Panels are radians.
    // Set start to the robot's actual pose before INIT (including when starting after autonomous).
    // Blue defaults rotated 180 degrees: (144-x, 144-y, heading+180).
    // Rotating swaps upper/lower sides; tune these shooting positions on your robot.
    public static Pose lowerSideTarget = poses.of(58, 12, -90);
    public static Pose upperSideTarget = poses.of(45, 108, 90);
    public static double switchingY = 72;
    public static double positionTolerance = 1;
    public static double headingToleranceDegrees = 2;
    // Hold position after shoot() completes to give the ball time to clear the launcher.
    public static double manualReleaseDelayMs = 300;

    @Override
    protected Alliance getAlliance() {
        return Alliance.RED;
    }
    @Override
    protected Pose getLowerSideTarget() {
        return lowerSideTarget;
    }
    @Override
    protected Pose getUpperSideTarget() {
        return upperSideTarget;
    }
    @Override
    protected double getSwitchingY() {
        return switchingY;
    }
    @Override
    protected double getManualReleaseDelayMs() {
        return manualReleaseDelayMs;
    }

    @Override
    protected double getTargetPoseTolerance() {
        return positionTolerance;
    }

    @Override
    protected double getTargetHeadingTolerance() {
        return Math.toRadians(headingToleranceDegrees);
    }
}
