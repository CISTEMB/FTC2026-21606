package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Libs.Commands;

public class Feeder extends SubsystemBase {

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
                () -> motor.setPower(.3),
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

    @Override
    public void periodic() {
        telemetry.addData("FeederCurrent", motor.getCurrent(CurrentUnit.AMPS));
    }
}
