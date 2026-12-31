package org.firstinspires.ftc.teamcode.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Configurable
public class Turret extends SubsystemBase {

    public static double kServoOffsetDegrees = 165;
    public static final double kServoMaxAngle = 1620;
    public static double kServoAngle = 0; // Test angle tunable live in Dashboard
    public static final double gearReduction = 4.5;
    public static boolean kTurretTestMode = false; // Toggle Test Mode live in Dashboard
    public static double maxTurretRange = 400;
    public static double kMaxTurretTurn = 180;

    public final Servo servo;
    public final Servo servo2;
    private final Telemetry telemetry;
    private double targetTurretAngle;

    public Turret(HardwareMap hw, Telemetry telemetry) {
        servo = hw.get(Servo.class, "TurretMotor");
        servo2 = hw.get(Servo.class, "TurretMotor2");

        servo.setDirection(Servo.Direction.FORWARD);
        servo2.setDirection(Servo.Direction.FORWARD);
        ((ServoControllerEx) servo.getController()).setServoPwmRange(servo.getPortNumber(), new PwmControl.PwmRange(500, 2500));
        ((ServoControllerEx) servo2.getController()).setServoPwmRange(servo2.getPortNumber(), new PwmControl.PwmRange(500, 2500));

        this.telemetry = telemetry;
    }

    private double lastAngle = 0;
    private long lastTimeNanos = System.nanoTime();
    private double angularVelocityDps = 0;
    private double lastPwmPosition = -1.0;

    public void setAngleRaw(double angle) {
        targetTurretAngle = angle;

        double servoAngle = (targetTurretAngle + kServoOffsetDegrees) * gearReduction;
        servoAngle = Math.max(0.0, Math.min(kServoMaxAngle, servoAngle));

        double pwmPosition = servoAngle / kServoMaxAngle;

        if (Math.abs(pwmPosition - lastPwmPosition) > 0.0005) {
            servo.setPosition(pwmPosition);
            servo2.setPosition(pwmPosition);
            lastPwmPosition = pwmPosition;
        }

        telemetry.addData("Turret:PwmPosition", pwmPosition);
        telemetry.addData("Turret:ServoAngle", servoAngle);
    }

    public Command setTurretAngle(double angle) {
        return Commands.run(() -> {
            if (kTurretTestMode) {
                setAngleRaw(kServoAngle);
            } else {
                setAngleRaw(angle);
            }
        }, this);
    }

    public Command runTestMode() {
        return Commands.run(() -> setAngleRaw(kServoAngle), this);
    }

    public double getTurretAngle() {
        if (servo == null) return targetTurretAngle;
        double servoAngle = servo.getPosition() * kServoMaxAngle;
        return (servoAngle / gearReduction) - kServoOffsetDegrees;
    }



    public double getTrueTurretAngle() {
        return getTurretAngle();
    }

    public double getAngleErrorDegrees() {
        return targetTurretAngle - getTurretAngle();
    }

    public Command setTurretSomeDegrees() {
        return Commands.run(() -> setAngleRaw(kServoAngle), this);
    }

    public double getAngularVelocityDps() {
        return angularVelocityDps;
    }

    @Override
    public void periodic() {
        long now = System.nanoTime();
        double dt = (now - lastTimeNanos) / 1e9;
        if (dt > 0.001) {
            double currentTrueAngle = getTrueTurretAngle();
            angularVelocityDps = (currentTrueAngle - lastAngle) / dt;
            lastAngle = currentTrueAngle;
            lastTimeNanos = now;
        }

        if (kTurretTestMode) {
            setAngleRaw(kServoAngle);
        }

        telemetry.addData("Turret:TestMode", kTurretTestMode);
        telemetry.addData("Turret:Target Angle", targetTurretAngle);
        telemetry.addData("Turret:Actual Angle", getTurretAngle());
        telemetry.addData("Turret:Vel DPS", angularVelocityDps);
    }
}
