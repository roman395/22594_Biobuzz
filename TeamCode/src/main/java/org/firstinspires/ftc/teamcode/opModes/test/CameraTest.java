package org.firstinspires.ftc.teamcode.opModes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Modules.Camera;

@TeleOp(name = "Camera servo test", group = "test")
@Configurable
public class CameraTest extends LinearOpMode {
    public static double angleDegrees = 45.0;
    Camera cam;
    @Override
    public void runOpMode() throws InterruptedException {
        cam = new Camera(hardwareMap, telemetry);
        waitForStart();
        while (opModeIsActive()) {
            cam.setCameraAngle(angleDegrees);
        }
    }
}
