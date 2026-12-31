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
    // Hardware
    private final DcMotorEx motor1;
    private final DcMotorEx motor2;
    private final DistanceSensor[] sensors = new DistanceSensor[4];

    // Sensor State & Filtering
    private final ElapsedTime sensorTimer = new ElapsedTime();
    private final Debouncer[] debouncers = new Debouncer[]{
            new Debouncer(25, Debouncer.DebounceType.Both),
            new Debouncer(25, Debouncer.DebounceType.Both),
            new Debouncer(25, Debouncer.DebounceType.Both),
            new Debouncer(25, Debouncer.DebounceType.Both)
    };
    private final boolean[] ballDetected = new boolean[4];
    private final double[] distancesMm = new double[4];
    private int ballCount = 0;
    private long lastTelemetryTimeMs = 0;

    // Helpers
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
        return ballCount >= 4;
    }

    public Command in() {
        if (isFull()) {
            return Commands.run(() -> {
                motor1.setPower(0.0);
                motor2.setPower(0.6);
            }, this);
        }
        return Commands.runEnd(() -> {
            motor1.setPower(0.8);
            motor2.setPower(0.6);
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
        }, this);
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
        // Poll distance sensors every 50ms
        if (sensorTimer.milliseconds() >= 50.0) {
            sensorTimer.reset();
            int count = 0;
            for (int i = 0; i < 4; i++) {
                if (sensors[i] != null) {
                    distancesMm[i] = sensors[i].getDistance(DistanceUnit.MM);
                    boolean rawHasBall = distancesMm[i] > 0 && distancesMm[i] < 120.0;
                    ballDetected[i] = debouncers[i].calculate(rawHasBall);
                } else {
                    ballDetected[i] = false;
                }
                if (ballDetected[i]) {
                    count++;
                }
            }
            ballCount = count;
        }

        long now = System.currentTimeMillis();
        if (now - lastTelemetryTimeMs > 100) {
            lastTelemetryTimeMs = now;
            telemetry.addData("Intake:BallCount", ballCount);
            telemetry.addData("Intake:Motor1 Current", motor1.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("Intake:Motor2 Current", motor2.getCurrent(CurrentUnit.AMPS));
        }
    }
}
