package org.firstinspires.ftc.teamcode.core;


import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Modules.Drivetrain;
import org.firstinspires.ftc.teamcode.Modules.Intake;
import org.firstinspires.ftc.teamcode.Modules.Launcher;

public abstract class teleOp extends LinearOpMode {
    private Drivetrain train;
    private Intake intake;
    private Launcher launcher;
    private GlobalVariables globalVariables = new GlobalVariables();
    public Telemetry telemetry;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = PanelsTelemetry.INSTANCE.getFtcTelemetry();
        train = new Drivetrain(hardwareMap, telemetry, globalVariables.getLastPose(), gamepad1);
        intake = new Intake(hardwareMap, telemetry);
        launcher = new Launcher(hardwareMap, telemetry);
        Scheduler.reset();
        launcher.start();
        train.start();
        intake.start();
        waitForStart();
        if (isStopRequested()) return;

        Scheduler.schedule(launcher.holding());
        Command shootCommand = launcher.shoot();
        Command intakeCommand = intake.intake();
        Command reverseCommand = intake.reverse();
        Command autoShootCommand = null;
        Scheduler.schedule(train.manualDriving());
        while (opModeIsActive()) {
            boolean autoShooting = autoShootCommand != null && Scheduler.isScheduled(autoShootCommand);
            if (gamepad1.y && !autoShooting && !Scheduler.isScheduled(shootCommand) && Math.abs(launcher.getError()) < 15)
                Scheduler.schedule(shootCommand);
            if (gamepad1.b && Math.abs(launcher.getError()) < 15) {
                Scheduler.cancel(reverseCommand);
                if (!Scheduler.isScheduled(intakeCommand))
                    Scheduler.schedule(intakeCommand);
            } else if (gamepad1.a) {
                Scheduler.cancel(intakeCommand);
                if (!Scheduler.isScheduled(reverseCommand))
                    Scheduler.schedule(reverseCommand);
            } else {
                Scheduler.cancel(intakeCommand);
                Scheduler.cancel(reverseCommand);
                /*if (!Scheduler.isScheduled(reverseCommand))
                    Scheduler.schedule(reverseCommand);*/
            }
            if (gamepad1.rightBumperWasPressed() && !autoShooting && !Scheduler.isScheduled(shootCommand)) {
                Pose targetPose = train.getPose().y() > getSwitchingY() ? getUpperSideTarget() : getLowerSideTarget();
                // The sequence owns the follower through the shot and the clearance delay.
                // Keep updating the follower below so it holds the target during the wait.
                autoShootCommand = train.goTo(targetPose, getTargetPoseTolerance(), getTargetHeadingTolerance())
                        .then(Commands.waitMs(getManualReleaseDelayMs()), shootCommand, Commands.waitMs(getManualReleaseDelayMs()));
                Scheduler.schedule(autoShootCommand);
            }
            Scheduler.execute();
            launcher.addTelemetry();
            train.addTelemetry();
            telemetry.update();
            train.update();
        }
        Scheduler.reset();
        train.stop();
        launcher.stop();
        intake.stop();
    }

    protected abstract Alliance getAlliance();

    protected abstract Pose getLowerSideTarget();

    protected abstract Pose getUpperSideTarget();

    protected abstract double getSwitchingY();

    protected abstract double getTargetPoseTolerance();

    protected abstract double getTargetHeadingTolerance();

    protected double getManualReleaseDelayMs() {
        return 150;
    }
}
