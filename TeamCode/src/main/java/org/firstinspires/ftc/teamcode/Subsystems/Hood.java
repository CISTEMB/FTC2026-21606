package org.firstinspires.ftc.teamcode.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.Libs.Commands;

@Configurable
public class Hood extends SubsystemBase {
    //constants
    public static double kDownPose = 0.83;
    public static double kMiddlePose = 0.78;
    public static double kUpPose = 0.72;

    //Hardware
    private final Servo servo;

    public Hood(HardwareMap hw) {
        servo = hw.get(Servo.class, "HoodMotor");


        //Helpers

    }

    public Command up() {
        return Commands.run(
                () -> servo.setPosition(kUpPose),
                this


        );
    }

    public Command middle() {
        return Commands.run(
                () -> servo.setPosition(kMiddlePose),
                this


        );
    }

    public Command down() {
        return Commands.run(
                () -> servo.setPosition(kDownPose),
                this

        );
    }

}
