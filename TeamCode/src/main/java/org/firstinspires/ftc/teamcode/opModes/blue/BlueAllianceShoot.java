package org.firstinspires.ftc.teamcode.opModes.blue;

import static com.pedropathing.api.Paths.*;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.core.autonom;

@Configurable
@Autonomous(name = "Blue Alliance Shoot", group = "Blue")
public class BlueAllianceShoot extends autonom {
    private static final PoseFactory poseFactory = PoseFactory.degrees();

    // Paste visualizer pose fields here; use public static to expose them in Panels.
    // The factory takes degrees; the resulting Pose stores its heading in radians.
    public static Pose start = poseFactory.of(86.6069, 133.4498, 90);
    public static Pose goToShoot = poseFactory.of(83.7039, 107.2893, 90);
    public static Pose park = poseFactory.of(128.551, 48.4469, 82.3179);
    public static Pose parkControl1 = poseFactory.of(134.7978, 94.759, 0);

    public static double positionTolerance = 1.0;
    public static double headingToleranceDegrees = 3.0;
    public static double chargeTolerance = 10.0;

    private enum State { START, GO_TO_SHOOT, WAIT_FOR_CHARGE, SHOOT, GO_PARK, DONE }

    private State state = State.START;
    private Command activeCommand;

    // Paste visualizer path methods directly into this class (without another class wrapper).
    public Path goToShoot() {
        return Paths.line(start, goToShoot).constant(goToShoot);
    }

    public Path park() {
        return Paths.curve(goToShoot, parkControl1, park).reverseTangent();
    }

    @Override
    public Pose getStartPose() {
        return start;
    }

    @Override
    public void sequence() {
        switch (state) {
            case START:
                activeCommand = train.follow(goToShoot(), positionTolerance,
                        Math.toRadians(headingToleranceDegrees));
                Scheduler.schedule(activeCommand);
                state = State.GO_TO_SHOOT;
                break;
            case GO_TO_SHOOT:
                if (!Scheduler.isScheduled(activeCommand)) {
                    state = State.WAIT_FOR_CHARGE;
                }
                break;
            case WAIT_FOR_CHARGE:
                if (Math.abs(launcher.getError()) < chargeTolerance) {
                    activeCommand = launcher.shoot();
                    Scheduler.schedule(activeCommand);
                    state = State.SHOOT;
                }
                break;
            case SHOOT:
                if (!Scheduler.isScheduled(activeCommand)) {
                    activeCommand = train.follow(park(), positionTolerance,
                            Math.toRadians(headingToleranceDegrees));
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
