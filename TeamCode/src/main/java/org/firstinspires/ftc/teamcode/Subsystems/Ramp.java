package org.firstinspires.ftc.teamcode.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.Libs.Commands;

@Configurable
public class Ramp extends SubsystemBase {
    //constants
    public static double kDownPose = 0.8;
    public static double kMiddlePose = 0.6;
    public static double kUpPose = 0.3;

    //Hardware
    private final Servo servo;
    private final Servo servo2;
    private double lastSetPosition = -1.0;

    public Ramp(HardwareMap hw) {
        servo = hw.get(Servo.class, "RampMotor");
        servo2 = hw.get(Servo.class, "Ramp2Servo");

        servo.setDirection(Servo.Direction.REVERSE);
    }

    public void setPosition(double targetPosition) {
        if (Math.abs(targetPosition - lastSetPosition) > 0.0005) {
            servo.setPosition(targetPosition);
            servo2.setPosition(targetPosition);
            lastSetPosition = targetPosition;
        }
    }

    public Command up() {
        return Commands.run(() -> setPosition(kUpPose), this);
    }

    public Command middle() {
        return Commands.run(() -> setPosition(kMiddlePose), this);
    }

    public Command down() {
        return Commands.run(() -> setPosition(kDownPose), this);
    }
}
