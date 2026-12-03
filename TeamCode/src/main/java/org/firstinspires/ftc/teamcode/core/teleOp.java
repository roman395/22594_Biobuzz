package org.firstinspires.ftc.teamcode.core;

import com.bylazar.field.PanelsField;
import com.bylazar.lights.PanelsLights;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Modules.Drivetrain;
import org.firstinspires.ftc.teamcode.Modules.Intake;
import org.firstinspires.ftc.teamcode.Modules.Launcher;

public abstract class teleOp extends LinearOpMode {
    private Drivetrain train;
    private Intake intake;
    private Launcher launcher;
    private GlobalVariables globalVariables = new GlobalVariables();
    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = PanelsTelemetry.INSTANCE.getFtcTelemetry();
        train = new Drivetrain(hardwareMap, telemetry,globalVariables.getLastPose(), gamepad1);
        intake = new Intake(hardwareMap, telemetry);
        launcher = new Launcher(hardwareMap, telemetry);
        Scheduler.reset();
        try {
            launcher.start();
            train.start();
            intake.start();
            telemetry.addData("Alliance", getAlliance());
            telemetry.addLine("Set start to actual field pose before INIT. Targets use Pedro inches/radians.");
            telemetry.addLine("Left bumper: align and hold. Right bumper: manual. Triggers: turn.");
            telemetry.update();
            waitForStart();
            if (isStopRequested()) return;

            Scheduler.schedule(launcher.holding());
            Command shootCommand = launcher.shoot();
            Command intakeCommand = intake.intake();
            Command reverseCommand = intake.reverse();
            while (opModeIsActive()) {
                train.updateTeleOp(getLowerSideTarget(), getUpperSideTarget(), getSwitchingY());

                if (gamepad1.yWasPressed() && !Scheduler.isScheduled(shootCommand)
                        && Math.abs(launcher.getError()) < 10) Scheduler.schedule(shootCommand);
                if (gamepad1.b && Math.abs(launcher.getError()) < 20) {
                    Scheduler.cancel(reverseCommand);
                    if (!Scheduler.isScheduled(intakeCommand)) Scheduler.schedule(intakeCommand);
                } else if (gamepad1.a) {
                    Scheduler.cancel(intakeCommand);
                    if (!Scheduler.isScheduled(reverseCommand)) Scheduler.schedule(reverseCommand);
                } else {
                    Scheduler.cancel(intakeCommand);
                    if (!Scheduler.isScheduled(reverseCommand)) Scheduler.schedule(reverseCommand);
                }
                Scheduler.execute();
                launcher.addTelemetry();
                train.addTelemetry();
                telemetry.update();
                idle();
            }
        } finally {
            Scheduler.reset();
            train.stop();
            launcher.stop();
            intake.stop();
        }

    }

    protected abstract Alliance getAlliance();
    protected abstract Pose getLowerSideTarget();
    protected abstract Pose getUpperSideTarget();
    protected abstract double getSwitchingY();
}
