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
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Module;

public class Camera extends Module {
    private static final double SERVO_TRAVEL_DEGREES = 270.0;
    private static final int FIRST_HIVE_TAG_ID = 30;
    private static final int LAST_HIVE_TAG_ID = 45;
    private static final int FIRST_POSITIVE_X_TAG_ID = 34;
    private static final int LAST_POSITIVE_X_TAG_ID = 41;
    private static final double MAX_HIVE_UP_ANGLE_DEGREES = 90;
    private static final int MIN_PIPELINE_INDEX = 0;
    private static final int MAX_PIPELINE_INDEX = 9;
    private static final int RED_PIPELINE_INDEX = 0;
    private static final int BLUE_PIPELINE_INDEX = 1;
    private static final int DEFAULT_PIPELINE_INDEX = 2;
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

    /**
     * Returns a corrected field pose (meters) only when the cell containing {@code id}
     * is near its raised scoring position. Returns null for missing/stale data, a lowered
     * cell, or a pose inconsistent with a level robot whose origin is on the floor.
     * This is a vision estimate, not a guarantee that a shot will score.
     *
     * Requires the matching BluePowerRobotics Team19725 BIOBUZZ_HiveFlat map, Full 3D,
     * and Snap to Ground disabled. Configure the actual camera mounting pose in Limelight
     * and hold the camera servo at that calibrated angle while using this method.
     * The returned axes/origin are those of the fmap, not Pedro's corner-origin frame.
     */
    public Pose3D getRobotPoseWhenHiveUp(int id) {
        if (id < FIRST_HIVE_TAG_ID || id > LAST_HIVE_TAG_ID) return null;
        LLResult result = limelight3A.getLatestResult();
        if (result == null || !result.isValid()
                || result.getStaleness() > CameraConfig.maxPoseAgeMs) return null;

        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (tag.getFiducialId() == id) {
                return correctScoringHivePose(tag.getRobotPoseFieldSpace(), id,
                        CameraConfig.hivePivotHeightMeters, CameraConfig.hiveUpAngleDegrees,
                        CameraConfig.hiveAngleToleranceDegrees, CameraConfig.robotHeightToleranceMeters);
            }
        }
        return null;
    }

    // Flat-map model: T_real = rotation about the hive's Y-axis pivot * T_flat.
    // Reference geometry: https://github.com/BluePowerRobotics/Team19725_BIOBUZZ/tree/master/fmaps
    // Package access allows synthetic geometry tests without camera hardware.
    static Pose3D correctScoringHivePose(Pose3D raw, int id, double pivotHeight,
                                        double upAngleDegrees, double angleToleranceDegrees,
                                        double heightTolerance) {
        if (raw == null || id < FIRST_HIVE_TAG_ID || id > LAST_HIVE_TAG_ID
                || !Double.isFinite(pivotHeight) || pivotHeight <= 0
                || !Double.isFinite(upAngleDegrees) || upAngleDegrees <= 0 || upAngleDegrees >= MAX_HIVE_UP_ANGLE_DEGREES
                || !Double.isFinite(angleToleranceDegrees) || angleToleranceDegrees <= 0
                || angleToleranceDegrees >= upAngleDegrees
                || !Double.isFinite(heightTolerance) || heightTolerance <= 0) return null;

        Position p = raw.getPosition().toUnit(DistanceUnit.METER);
        YawPitchRollAngles angles = raw.getOrientation();
        double yaw = angles.getYaw(AngleUnit.RADIANS);
        double pitch = angles.getPitch(AngleUnit.RADIANS);
        double roll = angles.getRoll(AngleUnit.RADIANS);
        if (!Double.isFinite(p.x) || !Double.isFinite(p.y) || !Double.isFinite(p.z)
                || !Double.isFinite(yaw) || !Double.isFinite(pitch) || !Double.isFinite(roll)) return null;

        // R_flat = Rz(yaw) Ry(pitch) Rx(roll). For a level robot, its up vector
        // is independent of heading, so it reveals hive tilt even at yaw = +/-90 deg.
        double cy = Math.cos(yaw), sy = Math.sin(yaw);
        double cp = Math.cos(pitch), sp = Math.sin(pitch);
        double cr = Math.cos(roll), sr = Math.sin(roll);
        double r00 = cy * cp, r10 = sy * cp, r20 = -sp;
        double r01 = cy * sp * sr - sy * cr, r21 = cp * sr;
        double r02 = cy * sp * cr + sy * sr, r22 = cp * cr;
        double hiveAngle = -Math.atan2(r02, r22);

        // In these maps IDs 34..41 lie on +X; lifting that end is negative Y rotation.
        double expectedAngle = Math.toRadians((id >= FIRST_POSITIVE_X_TAG_ID && id <= LAST_POSITIVE_X_TAG_ID)
                ? -upAngleDegrees : upAngleDegrees);
        double tolerance = Math.toRadians(angleToleranceDegrees);
        if (Math.abs(hiveAngle - expectedAngle) > tolerance) return null;

        double c = Math.cos(hiveAngle), s = Math.sin(hiveAngle);
        double correctedR22 = -s * r02 + c * r22;
        if (correctedR22 < Math.cos(tolerance)) return null; // Robot must be upright.
        double x = c * p.x + s * (p.z - pivotHeight);
        double z = -s * p.x + c * (p.z - pivotHeight) + pivotHeight;
        if (Math.abs(z) > heightTolerance) return null;

        double correctedYaw = Math.atan2(r10, c * r00 + s * r20);
        double correctedPitch = Math.asin(Math.max(-1.0, Math.min(1.0, s * r00 - c * r20)));
        double correctedRoll = Math.atan2(-s * r01 + c * r21, correctedR22);
        return new Pose3D(new Position(DistanceUnit.METER, x, p.y, z, p.acquisitionTime),
                new YawPitchRollAngles(AngleUnit.RADIANS, correctedYaw, correctedPitch,
                        correctedRoll, angles.getAcquisitionTime()));
    }

    /** Select the pipeline containing the matching flat-hive map before reading poses. */
    public boolean setPipeline(int index) {
        if (index < MIN_PIPELINE_INDEX || index > MAX_PIPELINE_INDEX)
            throw new IllegalArgumentException("Pipeline must be " + MIN_PIPELINE_INDEX + ".." + MAX_PIPELINE_INDEX);
        return limelight3A.pipelineSwitch(index);
    }

    private void changeAllianceFilter(Alliance alliance) {
        if (alliance == Alliance.RED)
            limelight3A.pipelineSwitch(RED_PIPELINE_INDEX);
        else if (alliance == Alliance.BLUE)
            limelight3A.pipelineSwitch(BLUE_PIPELINE_INDEX);
        else
            limelight3A.pipelineSwitch(DEFAULT_PIPELINE_INDEX);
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
    // Flat-hive localization: pivot at (0, y, height), rotating about the field Y axis.
    public static double hivePivotHeightMeters = 1.1165;
    public static double hiveUpAngleDegrees = 30.0;
    public static double hiveAngleToleranceDegrees = 5.0;
    public static double robotHeightToleranceMeters = 0.15;
    public static long maxPoseAgeMs = 250;
}
