package org.firstinspires.ftc.teamcode.Modules;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.core.Module;

public class Intake extends Module {
    private static final int INTAKE_COMMAND_PRIORITY = 0;
    private final DcMotorEx motorEx;

    public Intake(HardwareMap hardwareMap, Telemetry telemetry) {
        super(hardwareMap, telemetry);
        motorEx = hardwareMap.get(DcMotorEx.class, IntakeConfig.motorName);
        motorEx.setDirection(DcMotorSimple.Direction.REVERSE);
        motorEx.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorEx.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void start() {
        motorEx.setPower(0);
    }

    @Override
    public void stop() {
        motorEx.setPower(0);
    }

    public Command intake() {
        return Command.build()
                .setStart(() -> {
                })
                .setExecute(() -> {
                    motorEx.setPower(IntakeConfig.intakePower);
                })
                .setEnd(endCondition -> {
                    motorEx.setPower(0);
                })
                .setDone(() -> false)
                .requiring(motorEx)
                .setInterruptedBehavior(InterruptedBehavior.END)
                .setConflictBehavior(ConflictBehavior.CANCEL)
                .setPriority(INTAKE_COMMAND_PRIORITY);
    }

    public Command reverse() {
        return Command.build()
                .setStart(() -> {
                })
                .setExecute(() -> {
                    motorEx.setPower(-IntakeConfig.intakePower);
                })
                .setEnd(endCondition -> {
                    motorEx.setPower(0);
                })
                .setDone(() -> false)
                .requiring(motorEx)
                .setInterruptedBehavior(InterruptedBehavior.END)
                .setConflictBehavior(ConflictBehavior.CANCEL)
                .setPriority(INTAKE_COMMAND_PRIORITY);
    }
}

@Configurable
class IntakeConfig {
    public static String motorName = "intake";
    public static double intakePower = -1;
}