package org.firstinspires.ftc.teamcode.opModes.universal;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Modules.Drivetrain;
@Autonomous
public class pushForward extends LinearOpMode {
    private static final double FORWARD_POWER = 0.1;
    Drivetrain drivetrain;
    @Override
    public void runOpMode() throws InterruptedException {
        drivetrain = new Drivetrain(hardwareMap, telemetry, new Pose(0,0, 0), gamepad1);
        waitForStart();
        while (opModeIsActive()) {
            drivetrain.setPowerForward(FORWARD_POWER);
        }
    }
}
