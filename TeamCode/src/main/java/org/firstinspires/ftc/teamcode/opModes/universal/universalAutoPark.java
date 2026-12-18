package org.firstinspires.ftc.teamcode.opModes.universal;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.core.autonom;

@Autonomous
@Configurable
public class universalAutoPark extends autonom {
    private static final PoseFactory poseFactory = PoseFactory.degrees();

    // Paste visualizer pose fields here; use public static to expose them in Panels.
    // The factory takes degrees; the resulting Pose stores its heading in radians.
    // Blue route rotated 180 degrees: (x, y, heading) -> (144-x, 144-y, heading+180).
    public static Pose start = poseFactory.of(61.7, 135.1, 90);
    public static Pose goToShoot = poseFactory.of(58, 125, 90);
    public static Pose park = poseFactory.of(10, 110, 0);
    public static double positionTolerance = 1.0;
    public static double headingToleranceDegrees = 3.0;
    public static double chargeTolerance = 10.0;
    public static long millisDelay = 12000;
    private enum State { START, GO_TO_SHOOT, WAIT_FOR_CHARGE, SHOOT, GO_PARK, DONE }

    private State state = State.START;
    private ElapsedTime timer = new ElapsedTime();
    private Command activeCommand;

    // Paste visualizer path methods directly into this class (without another class wrapper).
    public Path goToShoot() {
        return Paths.line(start, goToShoot).constant(goToShoot);
    }

    public Path park() {
        return Paths.line(goToShoot, park).linear(goToShoot, park);
    }

    @Override
    public Pose getStartPose() {
        return start;
    }

    @Override
    public void sequence() {
        switch (state) {
            case START:
                activeCommand =
                        train.follow(goToShoot(), positionTolerance, Math.toRadians(headingToleranceDegrees));
                Scheduler.schedule(activeCommand);
                state = State.GO_TO_SHOOT;
                break;
            case GO_TO_SHOOT:
                if (!Scheduler.isScheduled(activeCommand)) {
                    state = State.WAIT_FOR_CHARGE;
                    timer.reset();
                }
                break;
            case WAIT_FOR_CHARGE:
                if (Math.abs(launcher.getError()) < chargeTolerance && timer.milliseconds() > millisDelay) {
                    activeCommand = launcher.shoot();
                    Scheduler.schedule(activeCommand);
                    state = State.SHOOT;
                }
                break;
            case SHOOT:
                if (!Scheduler.isScheduled(activeCommand)) {
                    activeCommand =
                            train.follow(park(), positionTolerance, Math.toRadians(headingToleranceDegrees));
                    Scheduler.schedule(activeCommand);
                    state = State.GO_PARK;
                }
                break;
            case GO_PARK:
                if (!Scheduler.isScheduled(activeCommand)) {
                    state = State.DONE;
                }
                break;
            case DONE:
                break;
        }
        telemetry.addData("Auto state", state);
    }
}
