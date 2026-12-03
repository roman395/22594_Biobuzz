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
    private Intake intake;
    protected Launcher launcher;
    private GlobalVariables globalVariables = new GlobalVariables();
    @Override
    public void runOpMode() throws InterruptedException {
        train = new Drivetrain(hardwareMap, telemetry, getStartPose(), gamepad1);
        camera = new Camera(hardwareMap, telemetry);
        intake = new Intake(hardwareMap, telemetry);
        launcher = new Launcher(hardwareMap, telemetry);

        Scheduler.reset();
        try {
            launcher.start();
            launcher.stop();
            train.start();
            camera.start();
            intake.start();
            waitForStart();
            if (isStopRequested()) return;

            if (shouldChargeLauncher()) {
                Scheduler.schedule(launcher.holding());
            }
            while (opModeIsActive()) {
                train.update();
                Scheduler.execute();
                sequence();
                telemetry.update();
                idle();
            }
            globalVariables.setLastPose(train.getPose());
        } finally {
            Scheduler.reset();
            train.stop();
            launcher.stop();
            intake.stop();
            camera.stop();
            globalVariables.setLastPose(train.getPose());
        }
        globalVariables.setLastPose(train.getPose());
    }

    public abstract Pose getStartPose();

    protected boolean shouldChargeLauncher() {
        return true;
    }

    public abstract void sequence();
}
