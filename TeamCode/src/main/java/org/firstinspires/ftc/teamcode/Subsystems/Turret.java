package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Turret extends SubsystemBase {

    public static final double kServoOffsetDegrees = 180;
    public static final double kServoMaxAngle = 1800;
    public static final double gearReduction = 4.5;
    public static double maxTurretRange = 400;
    public static double kMaxTurretTurn = 180;
    static final double minVoltage = 0.01;
    public static final double maxVoltage = 3.5;
    final double centerVoltage = 1.64;
    final double voltsPerDegree = 0.002642;

    public final Servo servo;
    public final Servo servo2;
    private AnalogInput potentiometer;
    private final AnalogInput potentiometer2;
    private final Telemetry telemetry;
    private double targetTurretAngle;
    public Turret(HardwareMap hw, Telemetry telemetry) {
        servo = hw.get(Servo.class, "TurretMotor");
        servo2 = hw.get(Servo.class, "TurretMotor2");
        potentiometer = hw.get(AnalogInput.class, "potentiometer");
        potentiometer2 = hw.get(AnalogInput.class, "potentiometer2");

        servo.setDirection(Servo.Direction.FORWARD);
        servo2.setDirection(Servo.Direction.FORWARD);
        ((ServoControllerEx)servo.getController()).setServoPwmRange(servo.getPortNumber(), new PwmControl.PwmRange(500,2500));
        ((ServoControllerEx)servo2.getController()).setServoPwmRange(servo2.getPortNumber(), new PwmControl.PwmRange(500,2500));


        this.telemetry = telemetry;

    }

    private double lastAngle = 0;
    private long lastTimeNanos = System.nanoTime();
    private double angularVelocityDps = 0;
    private double lastPwmPosition = -1.0;


    public Command setTurretAngle(double angle) {
        return Commands.run ( () -> {
            targetTurretAngle = angle;

            double servoAngle = (targetTurretAngle +kServoOffsetDegrees) * gearReduction;
            servoAngle = Math.max(0.0, Math.min(kServoMaxAngle, servoAngle));

            double pwmPosition = servoAngle / kServoMaxAngle;

            if (Math.abs(pwmPosition - lastPwmPosition) > 0.0005) {
                servo.setPosition(pwmPosition);
                servo2.setPosition(pwmPosition);
                lastPwmPosition = pwmPosition;
            }

            telemetry.addData("Turret:PwmPosition", pwmPosition);
            telemetry.addData("Turret:ServoAngle", servoAngle);

        }, this);
    }



    public double getTurretAngle() {
        return servo.getPosition() * 1800 * 4.5;
    }

    public double getAngularVelocityDps() {
        return angularVelocityDps;
    }

    @Override
    public void periodic() {
        long now = System.nanoTime();
        double dt = (now - lastTimeNanos) / 1e9;
        if (dt > 0.001) {
            angularVelocityDps = (targetTurretAngle - lastAngle) / dt;
            lastAngle = targetTurretAngle;
            lastTimeNanos = now;
        }
        telemetry.addData("Turret:Target Angle", targetTurretAngle);
        telemetry.addData("Turret:Vel DPS", angularVelocityDps);
    }
}
