package org.firstinspires.ftc.teamcode.opModes.blue;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.core.teleOp;
@TeleOp(name = "Teleop blue", group = "Teleop")
public class TeleOpBlue extends teleOp{
    @Override
    protected Pose getStartPose() {
        return new Pose(0,0, Math.toRadians(90));
    }
}
