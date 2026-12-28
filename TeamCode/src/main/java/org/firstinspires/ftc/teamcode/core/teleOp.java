package org.firstinspires.ftc.teamcode.core;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Modules.Drivetrain;
import org.firstinspires.ftc.teamcode.Modules.Intake;
import org.firstinspires.ftc.teamcode.Modules.Launcher;

public abstract class teleOp extends LinearOpMode {
    private static final double LAUNCHER_READY_TOLERANCE_DEGREES = 15;
    private static final double DEFAULT_MANUAL_RELEASE_DELAY_MS = 150;
    private Drivetrain train;
    private Intake intake;
    private Launcher launcher;
    private GlobalVariables globalVariables = new GlobalVariables();

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry);
        Pose start = globalVariables.getLastPose();
        train = new Drivetrain(hardwareMap, telemetry, start, gamepad1);
        intake = new Intake(hardwareMap, telemetry);
        launcher = new Launcher(hardwareMap, telemetry);
        Scheduler.reset();
        launcher.start();
        train.start();
        intake.start();
        waitForStart();
        if (isStopRequested())
            return;
        train.setPose(start);
        train.update();
        Scheduler.schedule(launcher.holding());
        Command shootCommand = launcher.shoot();
        Command intakeCommand = intake.intake();
        Command reverseCommand = intake.reverse();
        Command autoShootCommand = null;
        Scheduler.schedule(train.manualDriving());
        while (opModeIsActive()) {
            boolean autoShooting = autoShootCommand != null && Scheduler.isScheduled(autoShootCommand);
            if (gamepad1.leftBumperWasPressed() && autoShooting) {
                Scheduler.cancel(autoShootCommand);
            }
            if (gamepad1.y && !autoShooting && !Scheduler.isScheduled(shootCommand)
                    && Math.abs(launcher.getError()) < LAUNCHER_READY_TOLERANCE_DEGREES)
                Scheduler.schedule(shootCommand);
            if (gamepad1.b && Math.abs(launcher.getError()) < LAUNCHER_READY_TOLERANCE_DEGREES) {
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
            }
            if (gamepad1.rightBumperWasPressed() && !autoShooting && !Scheduler.isScheduled(shootCommand)) {
                Pose targetPose =
                        train.getPose().y() > getSwitchingY() ? getUpperSideTarget() : getLowerSideTarget();
                autoShootCommand =
                        train.goTo(targetPose, getTargetPoseTolerance(), getTargetHeadingTolerance())
                                .then(Commands.waitMs(getManualReleaseDelayMs()), shootCommand,
                                        Commands.waitMs(getManualReleaseDelayMs()));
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
        return DEFAULT_MANUAL_RELEASE_DELAY_MS;
    }
}
