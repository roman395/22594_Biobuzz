package org.firstinspires.ftc.teamcode.opModes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Modules.Drivetrain;
@Autonomous
public class testAuto extends LinearOpMode {
    Drivetrain drivetrain;
    ElapsedTime time = new ElapsedTime();
    @Override
    public void runOpMode() throws InterruptedException {
        drivetrain = new Drivetrain(hardwareMap, telemetry, new Pose(0,0,0), gamepad1);
        waitForStart();
        time.reset();
        while (opModeIsActive()){
            if(time.seconds() > 10)
                break;
            drivetrain.setPowerForward(-0.3);
        }
        drivetrain.setPowerForward(0);
    }
}
