package org.firstinspires.ftc.teamcode.opModes.test;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.Modules.Camera;
@Configurable
@TeleOp(name = "limeLight positioning Test", group = "tests")
public class CalibratedPositionTest extends LinearOpMode {
    private static final double CALIBRATION_ANGLE_DEGREES = 50;
    public static int tagId = 40;
    // Upload BIOBUZZ_HiveFlat_Blue.fmap here. Change before INIT if using another slot.
    public static int pipelineIndex = 1;
    Camera camera;
    Telemetry telemetry = PanelsTelemetry.INSTANCE.getFtcTelemetry();
    @Override
    public void runOpMode() throws InterruptedException {
        camera = new Camera(hardwareMap, telemetry);
        if (!camera.setPipeline(pipelineIndex)) {
            telemetry.addLine("Could not select Limelight pipeline");
            telemetry.update();
            return;
        }
        camera.start();
        try {
            // Fixed servo angle; configure the measured mounting pose at this angle in Limelight.
            camera.setCameraAngle(CALIBRATION_ANGLE_DEGREES);
            telemetry.addLine("Use the flat-hive map, Full 3D ON, Snap to Ground OFF.");
            telemetry.addLine("Calibrate Limelight mounting pose at servo command "
                    + CALIBRATION_ANGLE_DEGREES + " degrees.");
            telemetry.update();
            waitForStart();
            while (opModeIsActive()) {
                Pose3D pose = camera.getRobotPoseWhenHiveUp(tagId);
                telemetry.addData("Tag", tagId);
                telemetry.addData("My position (meters)", pose == null
                        ? "No accepted pose: cell not up, no fresh tag, or check calibration"
                        : pose.toString());
                telemetry.update();
                idle();
            }
        } finally {
            camera.stop();
        }
    }
}
