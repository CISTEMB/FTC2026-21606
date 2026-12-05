package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Libs.Commands;

public class Intake extends SubsystemBase {

    //Hardware
    private final DcMotorEx motor1;
    private final DcMotorEx motor2;
    private final DistanceSensor[] sensors = new DistanceSensor[4];
    private int ballCount = 0;


    //Helpers
    private final Telemetry telemetry;

    public Intake(HardwareMap hw, Telemetry telemetry) {

        motor1 = hw.get(DcMotorEx.class, "IntakeMotor");
        motor1.setDirection(DcMotorSimple.Direction.REVERSE);
        motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);



        motor2 = hw.get(DcMotorEx.class, "Intake2Motor");
        motor2.setDirection(DcMotorSimple.Direction.REVERSE);
        motor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        sensors[0] = hw.get(DistanceSensor.class, "Sensor1");
        sensors[1] = hw.get(DistanceSensor.class, "Sensor2");
        sensors[2] = hw.get(DistanceSensor.class, "Sensor3");
        sensors[3] = hw.get(DistanceSensor.class, "Sensor4");

        this.telemetry = telemetry;

    }

    public int getBallCount() {
        return ballCount;
    }
    public boolean isFull() {
        return ballCount == 4;
    }

    public Command in() {
        return Commands.runEnd(() -> {
            if (isFull()) {
                motor1.setPower(0.0);
                motor2.setPower(0.0);
            } else {
                motor1.setPower(0.6);
                motor2.setPower(0.8);
            }
        }, () -> {
            motor1.setPower(0.0);
            motor2.setPower(0.0);
        }, this);
    }

    public Command feed() {
        return Commands.runEnd(() -> {
                    motor1.setPower(0.8);
                    motor2.setPower(0.4);
                }, () -> {
                    motor1.setPower(0.0);
                    motor2.setPower(0.0);
                }, this

        );
    }

    public Command out() {
        return Commands.runEnd(() -> {
            motor1.setPower(-0.8);
            motor2.setPower(-0.8);
        }, () -> {
            motor1.setPower(0.0);
            motor2.setPower(0.0);
        }, this);

    }

    @Override
    public void periodic() {
        int count = 0;
        for (DistanceSensor sensor : sensors) {
            if (sensor.getDistance(DistanceUnit.MM) < 120) {
                count++;
            }
        }
        ballCount = count;

        telemetry.addData("Intake:BallCount", ballCount);
        telemetry.addData("Intake:Motor2 Current", motor2.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Intake:Motor1 Current", motor1.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Intake:Sensor1Distance", sensors[0].getDistance(DistanceUnit.MM));
        telemetry.addData("Intake:Sensor2Distance", sensors[1].getDistance(DistanceUnit.MM));
        telemetry.addData("Intake:Sensor3Distance", sensors[2].getDistance(DistanceUnit.MM));
        telemetry.addData("Intake:Sensor4Distance", sensors[3].getDistance(DistanceUnit.MM));


    }
}
