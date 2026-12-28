package org.firstinspires.ftc.teamcode.core;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Modules.Camera;
import org.firstinspires.ftc.teamcode.Modules.Drivetrain;
import org.firstinspires.ftc.teamcode.Modules.Intake;
import org.firstinspires.ftc.teamcode.Modules.Launcher;

public abstract class autonom extends LinearOpMode {
    protected Drivetrain train;
    private Camera camera;
    protected Intake intake;
    protected Launcher launcher;
    private GlobalVariables globalVariables = new GlobalVariables();

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry);
        if(!globalVariables.getAutoWas())
            train = new Drivetrain(hardwareMap, telemetry, getStartPose(), gamepad1);
        else {
            Pose start = globalVariables.getLastPose();
            train = new Drivetrain(hardwareMap, telemetry, start, gamepad1);
        }
        camera = new Camera(hardwareMap, telemetry);
        intake = new Intake(hardwareMap, telemetry);
        launcher = new Launcher(hardwareMap, telemetry);
        Scheduler.reset();
        launcher.start();
        launcher.stop();
        train.start();
        camera.start();
        intake.start();
        if(!globalVariables.getAutoWas())
            globalVariables.reset();
        waitForStart();
        if (isStopRequested())
            return;
        Scheduler.schedule(launcher.holding());
        while (opModeIsActive()) {
            train.update();
            train.addTelemetry();
            Scheduler.execute();
            sequence();
            telemetry.update();
            globalVariables.setLastPose(train.getPose());
        }
        Scheduler.reset();
        train.stop();
        launcher.stop();
        intake.stop();
        camera.stop();
    }

    public abstract Pose getStartPose();

    public abstract void sequence();
}
