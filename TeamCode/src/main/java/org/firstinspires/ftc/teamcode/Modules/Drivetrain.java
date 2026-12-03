package org.firstinspires.ftc.teamcode.Modules;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.core.Module;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Drivetrain extends Module {
    private final Follower follower;
    private final Gamepad gamepad;
    private final double turnPower = 0.75;
    private boolean leftBumperWasDown;
    private Pose alignmentTarget;

    public Drivetrain(HardwareMap hardwareMap, Telemetry telemetry, Pose startPose, Gamepad gamepad) {
        super(hardwareMap, telemetry);
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        this.gamepad = gamepad;
    }

    // Allows the same drive logic to be exercised with a follower without robot hardware.
    Drivetrain(Follower follower, Gamepad gamepad) {
        super(null, null);
        this.follower = follower;
        this.gamepad = gamepad;
    }

    @Override
    public void start() {
        leftBumperWasDown = false;
        alignmentTarget = null;
    }

    @Override
    public void stop() {
        alignmentTarget = null;
        leftBumperWasDown = false;
        follower.stop();
        follower.drivetrain.stop();
    }

    public void update() {
        follower.update();
    }

    public Pose getPose() {
        return follower.pose();
    }
    public void setPose(Pose newPose){
        follower.setPose(newPose);
    }

    /**
     * Odometry-only TeleOp driving. Left bumper snapshots the target for the current
     * field side and holds it until right bumper restores manual driving. Right wins
     * simultaneous presses; left must be released and pressed again after cancellation.
     * Call once per loop; this method also updates the follower.
     */
    public void updateTeleOp(Pose lowerSideTarget, Pose upperSideTarget, double switchingY) {
        boolean leftPressed = gamepad.left_bumper && !leftBumperWasDown;
        leftBumperWasDown = gamepad.left_bumper;
        if (gamepad.right_bumper) {
            alignmentTarget = null;
        } else if (leftPressed) {
            // Y == switchingY belongs to the lower side. Never retarget mid-alignment.
            Pose selected = follower.pose().y() > switchingY ? upperSideTarget : lowerSideTarget;
            alignmentTarget = new Pose(selected.x(), selected.y(), selected.heading());
            follower.hold(alignmentTarget);
        }
        if (alignmentTarget == null) driveManual();
        follower.update();
    }

    public boolean isAligning() {
        return alignmentTarget != null;
    }

    public Pose getAlignmentTarget() {
        return alignmentTarget;
    }

    public void addTelemetry() {
        telemetry.addData("Drive mode", isAligning() ? "ALIGN / HOLD" : "MANUAL");
        telemetry.addData("Odometry pose", follower.pose());
        telemetry.addData("Alignment target", isAligning() ? alignmentTarget : "None");
    }

    // Mode setter; updateTeleOp() or the owning command updates the follower afterward.
    public void driveManual() {
        alignmentTarget = null;
        follower.manual(-gamepad.left_stick_y, -gamepad.left_stick_x,
                -turnPower * (gamepad.right_trigger - gamepad.left_trigger));
    }

    // Drive directly to the target and keep holding it after the command completes.
    // The autonomous loop must continue calling update(), including while shooting.
    public Command goTo(Pose target, double positionTolerance, double headingTolerance) {
        return Command.build()
                .setStart(() -> follower.hold(target))
                .setDone(() -> isAtPose(target, positionTolerance, headingTolerance))
                .requiring(follower);
    }

    // Accepts paths exported by the Pedro visualizer, including curves and heading interpolation.
    public Command follow(Path path, double positionTolerance, double headingTolerance) {
        Pose target = path.endPose();
        return Command.build()
                .setStart(() -> {
                    follower.holdEnd.set(true);
                    follower.follow(path);
                })
                .setDone(() -> follower.atParametricEnd()
                        && isAtPose(target, positionTolerance, headingTolerance))
                .setEnd(condition -> {
                    if (condition == EndCondition.NATURALLY) {
                        follower.hold(target);
                    } else {
                        stop();
                    }
                })
                .requiring(follower);
    }

    private boolean isAtPose(Pose target, double positionTolerance, double headingTolerance) {
        Pose current = follower.pose();
        double headingError = target.heading() - current.heading();
        headingError = Math.atan2(Math.sin(headingError), Math.cos(headingError));
        return Math.hypot(target.x() - current.x(), target.y() - current.y())
                <= positionTolerance && Math.abs(headingError) <= headingTolerance;
    }

    public Command manualDriving() {
        return Command.build()
                .setStart(() -> {
                })
                .setExecute(() -> {
                    driveManual();
                    follower.update();
                })
                .setDone(() -> false)
                .requiring(follower)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND)
                .setConflictBehavior(ConflictBehavior.OVERRIDE)
                .setPriority(0);
    }

    public void setPowerForward(double powerForward){
        follower.manual(powerForward,0,0);
        follower.update();
    }
}
