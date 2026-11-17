package org.firstinspires.ftc.teamcode.core;

import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Modules.Camera;
import org.firstinspires.ftc.teamcode.Modules.Drivetrain;
import org.firstinspires.ftc.teamcode.Modules.Intake;
import org.firstinspires.ftc.teamcode.Modules.Launcher;

public abstract class teleOp extends LinearOpMode {
    private Drivetrain train;
    private Camera camera;
    private Intake intake;
    private Launcher launcher;
    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = PanelsTelemetry.INSTANCE.getFtcTelemetry();
        train = new Drivetrain(hardwareMap, telemetry,getStartPose(), gamepad1);
        camera = new Camera(hardwareMap, telemetry);
        intake = new Intake(hardwareMap, telemetry);
        launcher = new Launcher(hardwareMap, telemetry);

        launcher.start();
        train.start();
        camera.start();
        intake.start();
        Scheduler.schedule(train.manualDriving());
        Scheduler.schedule(launcher.holding());
        Command shootCommand = launcher.shoot();
        Command intakeCommand = intake.intake();
        Command reverseCommand = intake.reverse();
        waitForStart();
        while (opModeIsActive()) {
            if(gamepad1.yWasPressed() && !Scheduler.isScheduled(shootCommand) && Math.abs(launcher.getError()) < 10)
                Scheduler.schedule(shootCommand);
            launcher.addTelemetry();
            if (gamepad1.b && Math.abs(launcher.getError()) < 20) {
                Scheduler.cancel(reverseCommand);
                if (!Scheduler.isScheduled(intakeCommand)) {
                    Scheduler.schedule(intakeCommand);
                }
            } else if (gamepad1.a) {
                Scheduler.cancel(intakeCommand);
                if (!Scheduler.isScheduled(reverseCommand)) {
                    Scheduler.schedule(reverseCommand);
                }
            } else {
                Scheduler.cancel(intakeCommand);
                Scheduler.cancel(reverseCommand);
            }
            PanelsTelemetry.INSTANCE.getFtcTelemetry().update();
            Scheduler.execute();
        }
        Scheduler.reset();
    }
    protected abstract Pose getStartPose();

}
