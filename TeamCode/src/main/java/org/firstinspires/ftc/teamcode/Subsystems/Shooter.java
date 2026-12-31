package org.firstinspires.ftc.teamcode.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Libs.Commands;

import java.util.function.DoubleSupplier;

@Configurable
public class Shooter extends SubsystemBase {
    //Constants
    public static double kStP = 0.025;
    public static double kStV = 0.00;
    public static double kStS = 0;
    public static double kAtGoalPercentError = 0.025;
    public double kVelocityDipPercent = 0.1;

    //Hardware
    private final DcMotorEx motor;
    private final VoltageSensor voltageSensor;

    //State
    private double goalRPM;
    private double percentError;
    private final ElapsedTime recoveryTimer = new ElapsedTime();
    private boolean wasAtGoal = false;
    private boolean isRecovering = false;
    private double lastRecoveryMs = 0.0;

    // Performance Optimization: Voltage & Telemetry Caching
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double cachedBatteryVoltage = 12.0;
    private double lastSetPower = -1.0;
    private long lastTelemetryTimeMs = 0;

    //Helpers
    private final Telemetry telemetry;

    public Shooter(HardwareMap hw, Telemetry telemetry) {
        motor = hw.get(DcMotorEx.class, "ShooterMotor");
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        voltageSensor = hw.get(VoltageSensor.class, "Control Hub");
        if (voltageSensor != null) {
            cachedBatteryVoltage = voltageSensor.getVoltage();
        }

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

    @Override
    public void periodic() {
        if (voltageTimer.milliseconds() >= 200.0) {
            voltageTimer.reset();
            if (voltageSensor != null) {
                cachedBatteryVoltage = voltageSensor.getVoltage();
            }
        }

        double batteryVolt = cachedBatteryVoltage;
        double encoderRPM = motor.getVelocity() / 28.0 * 60.0 * (24.0 / 26.0);

        if (Math.abs(goalRPM) > 1) {
            //TODO Tune New FeedForward
            double ffVolts = kStS + kStV * goalRPM;
            double pidError = goalRPM - encoderRPM;
            percentError = (goalRPM - encoderRPM) / goalRPM;
            double pidVolts = kStP * pidError;

            double outputVolt = ffVolts + pidVolts;
            double outputPercent = batteryVolt > 1.0 ? outputVolt / batteryVolt : 0;

            // Only update power when delta > 0.005 to reduce hardware write overhead
            if (Math.abs(outputPercent - lastSetPower) > 0.005) {
                motor.setPower(outputPercent);
                lastSetPower = outputPercent;
            }
        } else {
            if (lastSetPower != 0) {
                motor.setPower(0);
                lastSetPower = 0;
            }
            percentError = 0;
            goalRPM = 0;
        }

        boolean atGoal = isAtGoalRPM();

        if (Math.abs(goalRPM) > 1) {
            // Detect a post-shot RPM drop
            if (wasAtGoal && !atGoal && encoderRPM < goalRPM) {
                recoveryTimer.reset();
                isRecovering = true;
            }

            // Detect Recovery  back to goal
            if (isRecovering && atGoal) {
                lastRecoveryMs = recoveryTimer.milliseconds();
                isRecovering = false;
            }

            wasAtGoal = atGoal;
        } else {
            // Reset tracking when shooter is turned off
            wasAtGoal = false;
            isRecovering = false;
        }

        long now = System.currentTimeMillis();
        if (now - lastTelemetryTimeMs > 100) {
            lastTelemetryTimeMs = now;
            telemetry.addData("Shooter GoalRPM", goalRPM);
            telemetry.addData("Shooter EncoderRPM", encoderRPM);
            telemetry.addData("Shooter PercentError", percentError);
            telemetry.addData("Shooter RecoveryMs", lastRecoveryMs);
            telemetry.addData("Shoot:hasShoot", hasShoot());
        }
    }
}
