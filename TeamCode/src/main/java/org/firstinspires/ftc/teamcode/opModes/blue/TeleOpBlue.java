package org.firstinspires.ftc.teamcode.opModes.blue;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.core.teleOp;
import org.firstinspires.ftc.teamcode.core.Alliance;

@Configurable
@TeleOp(name = "Teleop blue", group = "Teleop")
public class TeleOpBlue extends teleOp{
    private static final PoseFactory poses = PoseFactory.degrees();
    // Pedro field inches. Factory inputs are degrees; headings displayed in Panels are radians.
    // Set start to the robot's actual pose before INIT (including when starting after autonomous).
    public static Pose start = poses.of(86.6069, 133.4498, 90);
    // Defaults use the existing shooting pose and its reflection across the field's Y midpoint.
    // They retain the existing autonomous shooter's heading convention; tune on your robot.
    public static Pose lowerSideTarget = poses.of(83.7039, 36.7107, 270);
    public static Pose upperSideTarget = poses.of(83.7039, 107.2893, 90);
    public static double switchingY = 72;
    @Override protected Alliance getAlliance() { return Alliance.BLUE; }
    @Override protected Pose getLowerSideTarget() { return lowerSideTarget; }
    @Override protected Pose getUpperSideTarget() { return upperSideTarget; }
    @Override protected double getSwitchingY() { return switchingY; }
}
