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
            if (Math.abs(voltage - acceptedVoltage) > VOLTAGE_DEADBAND + 1e-12) {
                acceptedVoltage = voltage;
            }
            // Map the measured endpoints onto the curve's nominal 0..3.3 V range.
            double normalizedVoltage = 3.3 * Math.max(0.0, Math.min(1.0,
                    (acceptedVoltage - MIN_VOLTAGE) / (MAX_VOLTAGE - MIN_VOLTAGE)));
            double coefficient = 270.0 * normalizedVoltage + 445.5;
            double constant = 120285.0 - 36450.0 * normalizedVoltage;
            // Inverse of the hub's nonlinear voltage curve; stable even at 0 V.
            double angle = 2.0 * constant / (coefficient
                    + Math.sqrt(coefficient * coefficient - 4.0 * normalizedVoltage * constant));

            PanelsTelemetry.INSTANCE.getFtcTelemetry().addData("raw value:", voltage);
            PanelsTelemetry.INSTANCE.getFtcTelemetry().addData("angle:",    Math.round(angle * 10.0) / 10.0);
            PanelsTelemetry.INSTANCE.getFtcTelemetry().update();
        }
    }
}
