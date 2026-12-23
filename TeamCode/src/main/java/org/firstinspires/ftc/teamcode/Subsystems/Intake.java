package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.util.Debouncer;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Libs.Commands;

public class Intake extends SubsystemBase {

    //Hardware
    private final DcMotorEx motor1;
    private final DcMotorEx motor2;
    private final DistanceSensor[] sensors = new DistanceSensor[4];
    private final ElapsedTime sensorTimer = new ElapsedTime();
    private final Debouncer ballDebouncer = new Debouncer(25, Debouncer.DebounceType.Both); // 25ms
    private boolean cachedHasBall = false;
    private boolean cachedHasBall2 = false;
    private boolean cachedHasBall3 = false;
    private boolean cachedHasBall4 = false;
    private boolean wasBallDetected = false;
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
        // Poll every 50ms when intake/feeder runs (matches 2m sensor's internal refresh rate),
        double pollIntervalMs = 50.0;


        if (sensorTimer.milliseconds() >= pollIntervalMs) {
            double distMm = sensors[0].getDistance(DistanceUnit.MM);
            cachedHasBall = (distMm > 0 && distMm < 120);
            sensorTimer.reset();
        }
        if (sensorTimer.milliseconds() >= pollIntervalMs) {
            double distMm = sensors[1].getDistance(DistanceUnit.MM);
            cachedHasBall2 = (distMm > 0 && distMm < 120);
            sensorTimer.reset();
        }
        if (sensorTimer.milliseconds() >= pollIntervalMs) {
            double distMm = sensors[2].getDistance(DistanceUnit.MM);
            cachedHasBall3 = (distMm > 0 && distMm < 120);
            sensorTimer.reset();
        }
        if (sensorTimer.milliseconds() >= pollIntervalMs) {
            double distMm = sensors[3].getDistance(DistanceUnit.MM);
            cachedHasBall4 = (distMm > 0 && distMm < 120);
            sensorTimer.reset();
        }

        // Edge detection with 25ms debounce
        boolean isBallDetected = ballDebouncer.calculate(cachedHasBall);
        boolean isBallDetected2 = ballDebouncer.calculate(cachedHasBall);
        boolean isBallDetected3 = ballDebouncer.calculate(cachedHasBall);
        boolean isBallDetected4 = ballDebouncer.calculate(cachedHasBall);

        if (isBallDetected && !wasBallDetected) {
            ballCount = Math.min(4, ballCount + 1);
        } else if (!isBallDetected && wasBallDetected) {
            ballCount = Math.max(0, ballCount - 1);
        }
        if (isBallDetected2 && !wasBallDetected) {
            ballCount = Math.min(4, ballCount + 1);
        } else if (!isBallDetected2 && wasBallDetected) {
            ballCount = Math.max(0, ballCount - 1);
        }
        if (isBallDetected3 && !wasBallDetected) {
            ballCount = Math.min(4, ballCount + 1);
        } else if (!isBallDetected3 && wasBallDetected) {
            ballCount = Math.max(0, ballCount - 1);
        }
        if (isBallDetected4 && !wasBallDetected) {
            ballCount = Math.min(4, ballCount + 1);
        } else if (!isBallDetected4 && wasBallDetected) {
            ballCount = Math.max(0, ballCount - 1);
        }

        wasBallDetected = isBallDetected;


        telemetry.addData("Intake:BallCount", ballCount);
        telemetry.addData("Intake:Motor2 Current", motor2.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Intake:Motor1 Current", motor1.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Intake:Sensor1Distance", sensors[0].getDistance(DistanceUnit.MM));
        telemetry.addData("Intake:Sensor2Distance", sensors[1].getDistance(DistanceUnit.MM));
        telemetry.addData("Intake:Sensor3Distance", sensors[2].getDistance(DistanceUnit.MM));
        telemetry.addData("Intake:Sensor4Distance", sensors[3].getDistance(DistanceUnit.MM));


    }
}
