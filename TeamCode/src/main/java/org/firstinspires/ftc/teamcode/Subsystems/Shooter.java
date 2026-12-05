package org.firstinspires.ftc.teamcode.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Libs.Commands;

import java.util.function.DoubleSupplier;

@Configurable
public class Shooter extends SubsystemBase {
    //Constants
    public static double kStP = 0.025;
    public static double kStF = 0.005;
    public static double kGoalRPM = 3000;
    public static double kAtGoalPercentError = 0.025;
    public double kVelocityDipPercent = 0.1;

    //Hardware
    private final DcMotorEx motor;
    private final VoltageSensor voltageSensor;

    //State
    private double goalRPM;
    private double percentError;

    //Helpers
    private final Telemetry telemetry;

    public Shooter(HardwareMap hw, Telemetry telemetry) {
        motor = hw.get(DcMotorEx.class, "ShooterMotor");
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        voltageSensor = hw.get(VoltageSensor.class, "Control Hub");

        this.telemetry = telemetry;
    }

    public boolean isAtGoalRPM() {
        return Math.abs(percentError) < kAtGoalPercentError;
    }

    public boolean hasShoot() {
        return Math.abs(percentError) > kVelocityDipPercent;
    }

    public Command setRPM(double rpm) {
        return setRPM(() -> rpm);
    }

    public Command setRPM(DoubleSupplier rpm) {
        return Commands.runEnd(
                () -> goalRPM = rpm.getAsDouble(),
                () -> goalRPM = 0,
                this
        );
    }

    public Command stop() {
        return Commands.run(() -> goalRPM = 0, this);
    }

    @Override
    public void periodic() {
        //AngularVelocity to RPM
        double batteryVolt = voltageSensor.getVoltage();
        double encoderRPM = motor.getVelocity() / 28.0 * 60.0 * (24.0 / 26.0);

        if (Math.abs(goalRPM) > 1) {
            double ffVolts = kStF * goalRPM;
            double pidError = goalRPM - encoderRPM;
            percentError = (goalRPM - encoderRPM) / goalRPM;
            double pidVolts = kStP * pidError;

            double outputVolt = ffVolts + pidVolts;
            double outputPercent = batteryVolt > 1.0 ? outputVolt / batteryVolt : 0;
            motor.setPower(outputPercent);
            telemetry.addData("Shooter OutputVolts", outputVolt);
        } else {
            motor.setPower(0);
            percentError = 0;
            goalRPM = 0;
        }

        telemetry.addData("Shooter GoalRPM", goalRPM);
        telemetry.addData("Shooter EncoderRPM", encoderRPM);
        telemetry.addData("Shooter PercentError", percentError);
        telemetry.addData("Shoot:hasShoot", hasShoot());
    }
}
