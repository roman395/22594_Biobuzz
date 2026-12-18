package org.firstinspires.ftc.teamcode.opModes.universal;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.core.autonom;

@Autonomous
@Configurable
public class universalAutoShoot extends autonom {
    private static final PoseFactory poseFactory = PoseFactory.degrees();

    // Field coordinates are in inches; the factory accepts headings in degrees.
    public static Pose start = poseFactory.of(56.34, 9.05, -90);
    public static Pose goToShoot = poseFactory.of(58, 14, -90);
    public static Pose goTakeGarden = poseFactory.of(10, 9.05, 180);
    public static Pose park = poseFactory.of(2, 91.9, 0);
    public static Pose parkControl = poseFactory.of(15.17, 55.59, 0);
    public static double positionTolerance = 1.0;
    public static double headingToleranceDegrees = 2.0;
    public static double chargeTolerance = 10.0;
    public static double millisBeforeShoot = 200;
    public static double millisCollectGarden = 300;

    private enum State {
        START,
        GO_TO_SHOOT_PRELOAD, WAIT_FOR_CHARGE_PRELOAD, SHOOT_PRELOAD,
        GO_TO_GARDEN, COLLECT_GARDEN,
        RETURN_TO_SHOOT, WAIT_FOR_CHARGE_GARDEN, SHOOT_GARDEN,
        GO_PARK, DONE
    }

    private State state = State.START;
    private Command activeCommand;
    private Command intakeCommand;
    private Pose targetPose;

    public Path goToShoot(Pose current) {
        return Paths.line(current, goToShoot).linear(current, goToShoot);
    }

    public Path goToGarden() {
        Pose current = train.getPose();
        return Paths.line(current, goTakeGarden).linear(current, goTakeGarden);
    }

    public Path park() {
        Pose current = train.getPose();
        return Paths.curve(current, parkControl, park).linear(current, park);
    }

    @Override
    public Pose getStartPose() {
        return start;
    }

    @Override
    public void sequence() {
        switch (state) {
            case START:
                follow(goToShoot(train.getPose()), State.GO_TO_SHOOT_PRELOAD,
                        millisBeforeShoot);
                break;
            case GO_TO_SHOOT_PRELOAD:
                if (commandFinished()) {
                    state = State.WAIT_FOR_CHARGE_PRELOAD;
                }
                break;
            case WAIT_FOR_CHARGE_PRELOAD:
                if (launcherReady()) {
                    schedule(launcher.shoot(), State.SHOOT_PRELOAD);
                }
                break;
            case SHOOT_PRELOAD:
                if (commandFinished()) {
                    intakeCommand = intake.intake();
                    Scheduler.schedule(intakeCommand);
                    follow(goToGarden(), State.GO_TO_GARDEN, 0);
                }
                break;
            case GO_TO_GARDEN:
                if (commandFinished()) {
                    // Hold the garden endpoint with the intake running before returning.
                    schedule(Commands.waitMs(millisCollectGarden), State.COLLECT_GARDEN);
                }
                break;
            case COLLECT_GARDEN:
                if (commandFinished()) {
                    follow(goToShoot(train.getPose()), State.RETURN_TO_SHOOT,
                            millisBeforeShoot);
                }
                break;
            case RETURN_TO_SHOOT:
                if (commandFinished()) {
                    // Keep collecting through the return, then stop before firing.
                    Scheduler.cancel(intakeCommand);
                    intakeCommand = null;
                    state = State.WAIT_FOR_CHARGE_GARDEN;
                }
                break;
            case WAIT_FOR_CHARGE_GARDEN:
                if (launcherReady()) {
                    schedule(launcher.shoot(), State.SHOOT_GARDEN);
                }
                break;
            case SHOOT_GARDEN:
                if (commandFinished()) {
                    follow(park(), State.GO_PARK, 0);
                }
                break;
            case GO_PARK:
                if (commandFinished()) {
                    // The base autonomous loop keeps updating the follower to hold park.
                    state = State.DONE;
                }
                break;
            case DONE:
                break;
        }

        addAutoTelemetry();
    }

    private void follow(Path path, State nextState, double settleMillis) {
        targetPose = path.endPose();
        Command drive = train.follow(path, positionTolerance,
                Math.toRadians(headingToleranceDegrees));
        // Drivetrain holds the endpoint while this delay and the launcher run.
        if (settleMillis > 0) {
            drive = drive.then(Commands.waitMs(settleMillis));
        }
        schedule(drive, nextState);
    }

    private void schedule(Command command, State nextState) {
        activeCommand = command;
        Scheduler.schedule(command);
        state = nextState;
    }

    private boolean commandFinished() {
        return activeCommand != null && !Scheduler.isScheduled(activeCommand);
    }

    private boolean launcherReady() {
        return Math.abs(launcher.getError()) < chargeTolerance;
    }

    private void addAutoTelemetry() {
        telemetry.addData("Auto state", state);
        telemetry.addData("Launcher charge error", launcher.getError());
        if (targetPose != null) {
            Pose current = train.getPose();
            telemetry.addData("Auto target", targetPose.toString());
            telemetry.addData("Auto X error (in)", targetPose.x() - current.x());
            telemetry.addData("Auto Y error (in)", targetPose.y() - current.y());
            double headingError = targetPose.heading() - current.heading();
            telemetry.addData("Auto heading error (deg)", Math.toDegrees(
                    Math.atan2(Math.sin(headingError), Math.cos(headingError))));
        }
    }
}
