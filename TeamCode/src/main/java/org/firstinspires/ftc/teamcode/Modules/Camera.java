package org.firstinspires.ftc.teamcode.Modules;

import android.util.Range;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.GenericValue;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Module;

import java.util.List;

public class Camera extends Module {
    private static final double SERVO_TRAVEL_DEGREES = 270.0;
    private Limelight3A limelight3A;
    private Servo angleServo;
    private double currentAngle;

    public Camera(HardwareMap hardwareMap, Telemetry telemetry) {
        super(hardwareMap, telemetry);
        angleServo = hardwareMap.get(Servo.class, CameraConfig.servoName);
        angleServo.setDirection(Servo.Direction.FORWARD);
        limelight3A = hardwareMap.get(Limelight3A.class, CameraConfig.limeLightName);
        currentAngle = CameraConfig.startAngle;
    }

    @Override
    public void start() {
        limelight3A.start();
        setCameraAngle(currentAngle);
    }

    @Override
    public void stop() {
        limelight3A.stop();
    }

    //get Tx of AprilTag by id
    public double getTxHeadingByTag(int id) {
        LLResult result = limelight3A.getLatestResult();
        if (!result.isValid())
            return Double.NaN;
        for (LLResultTypes.FiducialResult fiducial :
                result.getFiducialResults()) {
            if (fiducial.getFiducialId() == id)
                return fiducial.getTargetXDegrees();
        }
        return Double.NaN;
    }

    //get distance to AprilTag by id
    public double getDistanceByTag(int id) {
        LLResult result = limelight3A.getLatestResult();
        if (!result.isValid())
            return Double.NaN;
        for (LLResultTypes.FiducialResult fiducial :
                result.getFiducialResults()) {
            if (fiducial.getFiducialId() == id)
                return fiducial.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.METER).z;
        }
        return Double.NaN;
    }

    public Pose3D getRobotPose3D(int id) {
        LLResult result = limelight3A.getLatestResult();
        if (!result.isValid())
            return null;
        for (LLResultTypes.FiducialResult fiducial :
                result.getFiducialResults()) {
            if (fiducial.getFiducialId() == id)
                return fiducial.getRobotPoseFieldSpace();
        }
        return null;
    }

    private void changeAllianceFilter(Alliance alliance) {
        if (alliance == Alliance.RED)
            limelight3A.pipelineSwitch(0);
        else if (alliance == Alliance.BLUE)
            limelight3A.pipelineSwitch(1);
        else
            limelight3A.pipelineSwitch(2);
        limelight3A.reloadPipeline();
    }

    private double degreesToServoPosition(double angleDegrees) {
        // Clockwise from position 1: 0 degrees = 1, 270 degrees = 0.
        return 1.0 - angleDegrees / SERVO_TRAVEL_DEGREES;
    }

    public void setCameraAngle(double degree) {
        currentAngle = CameraConfig.servoRangeDegree.clamp(degree);
        currentAngle = Math.max(0.0, Math.min(SERVO_TRAVEL_DEGREES, currentAngle));
        angleServo.setPosition(degreesToServoPosition(currentAngle));
    }

    // Raw calibration control; bypasses the configured degree limits.
    public void setRawAngle(double value){
        angleServo.setPosition(new Range<Double>(0.0, 1.0).clamp(value));
    }
}

@Configurable
class CameraConfig {
    public static String servoName = "limeServo";
    public static String limeLightName = "limelight";
    // All angles are degrees clockwise from servo position 1.
    public static double startAngle = 10;
    // Movement limits only; changing these does not change servo calibration.
    @GenericValue(tParam = Double.class)
    public static Range<Double> servoRangeDegree = new Range<>(5.0, 50.0);
}
