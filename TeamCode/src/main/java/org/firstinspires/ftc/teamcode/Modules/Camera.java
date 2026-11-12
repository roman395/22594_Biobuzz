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
    private Limelight3A limelight3A;
    private Servo angleServo;
    private double currentAngle;

    public Camera(HardwareMap hardwareMap, Telemetry telemetry) {
        super(hardwareMap, telemetry);
        angleServo = hardwareMap.get(Servo.class, CameraConfig.servoName);
        limelight3A = hardwareMap.get(Limelight3A.class, CameraConfig.limeLightName);
        currentAngle = CameraConfig.startAngle;
    }

    @Override
    public void start() {
        limelight3A.start();
        angleServo.setPosition(currentAngle);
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
        Range<Double> range = CameraConfig.servoRangeDegree;
        double minDegrees = range.getLower();
        double maxDegrees = range.getUpper();
        return (range.clamp(angleDegrees) - minDegrees) / (maxDegrees - minDegrees);
    }

    public void setCameraAngle(double degree) {
        currentAngle = degree;
        angleServo.setPosition(degreesToServoPosition(degree));
    }
}

@Configurable
class CameraConfig {
    public static String servoName = "limeServo";
    public static String limeLightName = "limelight";
    public static double startAngle = 90;
    @GenericValue(tParam = Double.class)
    public static Range<Double> servoRangeDegree = new Range<>(0.0, 0.0);
}
