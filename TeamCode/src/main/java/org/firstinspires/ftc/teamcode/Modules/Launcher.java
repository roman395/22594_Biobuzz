package org.firstinspires.ftc.teamcode.Modules;

import android.util.Range;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.GenericValue;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.core.Module;
import org.firstinspires.ftc.teamcode.core.PID;

public class Launcher extends Module {
    private final DcMotorEx master, slave;
    private final AnalogInput sensor;
    private final PID pid = new PID(LauncherConfig.chargingCoefficients).setIRange(LauncherConfig.iRange);
    private ElapsedTime sensorTimer = new ElapsedTime();
    private double filteredDistance = Double.NaN;

    public Launcher(HardwareMap map, Telemetry telemetry) {
        super(map, telemetry);
        master = hardwareMap.get(DcMotorEx.class, LauncherConfig.leftMotorName);
        slave = hardwareMap.get(DcMotorEx.class, LauncherConfig.rightMotorName);
        master.setDirection(DcMotorSimple.Direction.REVERSE);
        slave.setDirection(DcMotorSimple.Direction.FORWARD);
        master.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        slave.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        slave.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        master.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        sensor = hardwareMap.get(AnalogInput.class, LauncherConfig.potentiometer);
    }

    @Override
    public void start() {
        pid.reset();
    }

    @Override
    public void stop() {
        master.setPower(0);
        slave.setPower(0);
    }
    public Command holding() {
        return Command.build()
                .setStart(() -> {
                    pid.setTarget(LauncherConfig.chargeAngle);
                })
                .setExecute(() -> {
                    pid.setTarget(LauncherConfig.chargeAngle);
                    pid.setIRange(LauncherConfig.iRange);
                    if (master.getCurrent(CurrentUnit.MILLIAMPS) > LauncherConfig.chargeAmps)
                        pid.setCoefficients(LauncherConfig.holdingCoefficients);
                    else {
                        pid.setCoefficients(LauncherConfig.chargingCoefficients);
                        pid.reset();
                    }
                    double power = pid.calculate(getAngle(sensor));
                    master.setPower(power);
                    slave.setPower(power);
                })
                .setDone(() -> false)
                .requiring(master, slave)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND)
                .setPriority(0);
    }
    public double getError(){return pid.getError();}
    public Command shoot() {
        return Command.build()
                .setStart(() -> {
                    pid.setCoefficients(LauncherConfig.chargingCoefficients);
                    pid.reset();
                })
                .setExecute(() -> {
                    master.setPower(LauncherConfig.shootPower);
                    slave.setPower(LauncherConfig.shootPower);
                })
                .setEnd(endCondition -> {
                    master.setPower(0);
                    slave.setPower(0);
                    pid.reset();
                })
                .setDone(() -> getAngle(sensor) > LauncherConfig.chargeAngle + LauncherConfig.chargeAngleOffset)
                .requiring(master, slave)
                .setPriority(1);
    }

    public void addTelemetry() {
        telemetry.addData("I", pid.getI());
        telemetry.addData("error", pid.getError());
        telemetry.addData("current huy:", getAngle(sensor));
        telemetry.addData("target huy:", LauncherConfig.chargeAngle);
        telemetry.addData("Amps:", master.getCurrent(CurrentUnit.MILLIAMPS));
    }
    private double getAngle(AnalogInput pot) {
        double voltage = pot.getVoltage();
        double normalizedVoltage = 3.3 * Math.max(0.0,
                Math.min(1.0, voltage / 3.338));

        double coefficient = 270.0 * normalizedVoltage + 445.5;
        double constant = 120285.0 - 36450.0 * normalizedVoltage;

        return 2.0 * constant / (coefficient
                + Math.sqrt(coefficient * coefficient
                - 4.0 * normalizedVoltage * constant));
    }}

@Configurable
class LauncherConfig {
    public static String leftMotorName = "leftLaunch", rightMotorName = "rightLaunch", potentiometer = "pot";
    public static PIDFCoefficients chargingCoefficients = new PIDFCoefficients(-0.02, 0, 0, 0);
    public static PIDFCoefficients holdingCoefficients = new PIDFCoefficients(-0.06, 0, 0, 0); //-0.06 0.05
    @GenericValue(tParam = Double.class)
    public static Range<Double> iRange = new Range<>(-0.3, 0.3);
    public static double chargeAngle = 150; //65
    public static double chargeAngleOffset = 10;
    public static double chargeAmps = 1100;
    public static double shootPower = 1;

}
