package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.AnalogSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.FunctionalCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Libs.Commands;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Turret extends SubsystemBase {
    public static final double gearReduction = 4.5;
    public static double maxTurretRange = 400;
    public static double kMaxTurretTurn = 200;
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

    public double getTurretAngle() {
        return targetTurretAngle;
    }

    public double getCurrentAngle() {
        return getTurretAngle();
    }

    public void setTurretAngle(double angle) {
        targetTurretAngle = Math.max(-kMaxTurretTurn, Math.min(kMaxTurretTurn, angle));

        double physicalTurretAngle = targetTurretAngle + kMaxTurretTurn;
        double servoAngle = physicalTurretAngle * gearReduction;
        double pwmPosition = servoAngle / 1800.0;

        if (Math.abs(pwmPosition - lastPwmPosition) > 0.00005) {
            servo.setPosition(pwmPosition);
            servo2.setPosition(pwmPosition);
            lastPwmPosition = pwmPosition;
        }
    }

    public void setTargetAngle(double angle) {
        setTurretAngle(angle);
    }

    public void adjustTurretAngle(double angle) {
        setTurretAngle(getTurretAngle() + angle);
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
