package org.firstinspires.ftc.teamcode.opModes.test;

import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
@TeleOp(group = "test")
public class potentiometrTest extends LinearOpMode {
    private static final double VOLTAGE_DEADBAND = 0.002;
    private static final double MIN_VOLTAGE = 0.0;
    private static final double MAX_VOLTAGE = 3.338;
    private static final double VOLTAGE_COMPARISON_EPSILON = 1e-12;
    private static final double NOMINAL_VOLTAGE = 3.3;
    private static final double ANGLE_CURVE_LINEAR_SCALE = 270.0;
    private static final double ANGLE_CURVE_LINEAR_OFFSET = 445.5;
    private static final double ANGLE_CURVE_CONSTANT_OFFSET = 120285.0;
    private static final double ANGLE_CURVE_CONSTANT_SCALE = 36450.0;
    private static final double ANGLE_DISPLAY_SCALE = 10.0;

    AnalogInput pot;
    @Override
    public void runOpMode() throws InterruptedException {
        pot = hardwareMap.get(AnalogInput.class, "pot");
        waitForStart();
        double acceptedVoltage = pot.getVoltage();
        while (opModeIsActive())
        {
            double voltage = pot.getVoltage();
            // Hold the last accepted reading across the full +/- 0.001 V noise span.
            if (Math.abs(voltage - acceptedVoltage) > VOLTAGE_DEADBAND + VOLTAGE_COMPARISON_EPSILON) {
                acceptedVoltage = voltage;
            }
            // Map the measured endpoints onto the curve's nominal 0..3.3 V range.
            double normalizedVoltage = NOMINAL_VOLTAGE * Math.max(0.0, Math.min(1.0,
                    (acceptedVoltage - MIN_VOLTAGE) / (MAX_VOLTAGE - MIN_VOLTAGE)));
            double coefficient = ANGLE_CURVE_LINEAR_SCALE * normalizedVoltage + ANGLE_CURVE_LINEAR_OFFSET;
            double constant = ANGLE_CURVE_CONSTANT_OFFSET - ANGLE_CURVE_CONSTANT_SCALE * normalizedVoltage;
            // Inverse of the hub's nonlinear voltage curve; stable even at 0 V.
            double angle = 2.0 * constant / (coefficient
                    + Math.sqrt(coefficient * coefficient - 4.0 * normalizedVoltage * constant));

            PanelsTelemetry.INSTANCE.getFtcTelemetry().addData("raw value:", voltage);
            PanelsTelemetry.INSTANCE.getFtcTelemetry().addData("angle:",    Math.round(angle * ANGLE_DISPLAY_SCALE) / ANGLE_DISPLAY_SCALE);
            PanelsTelemetry.INSTANCE.getFtcTelemetry().update();
        }
    }
}
