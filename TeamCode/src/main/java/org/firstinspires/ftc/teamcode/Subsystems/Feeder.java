package org.firstinspires.ftc.teamcode.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Libs.Commands;
@Configurable
public class Feeder extends SubsystemBase {
public static double kStage = 0.5;
    //Hardware
    private final DcMotorEx motor;

    //Helpers
    private final Telemetry telemetry;

    public Feeder(HardwareMap hw, Telemetry telemetry) {
        motor = hw.get(DcMotorEx.class, "FeederMotor");


        this.telemetry = telemetry;

    }

    public Command in() {
        return Commands.runEnd(
                () -> motor.setPower(1),
                () -> motor.setPower(0),
                this
        );
    }

    public Command stage() {
        return Commands.runEnd(
                () -> motor.setPower(kStage),
                () -> motor.setPower(0),
                this
        );
    }

    public Command stall() {
        return Commands.runEnd(
                () -> motor.setPower(-0.09),
                () -> motor.setPower(0),
                this

        );
    }

    public Command out() {
        return Commands.runEnd(
                () -> motor.setPower(-1),
                () -> motor.setPower(0),
                this

        );
    }

    private long lastTelemetryTimeMs = 0;

    @Override
    public void periodic() {
        long now = System.currentTimeMillis();
        if (now - lastTelemetryTimeMs > 100) {
            lastTelemetryTimeMs = now;
            telemetry.addData("FeederCurrent", motor.getCurrent(CurrentUnit.AMPS));
        }
    }
}
