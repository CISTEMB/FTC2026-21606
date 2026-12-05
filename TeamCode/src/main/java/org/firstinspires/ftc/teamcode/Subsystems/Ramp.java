package org.firstinspires.ftc.teamcode.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Libs.Commands;

@Configurable
public class Ramp extends SubsystemBase {
    //constants
    public static  double kDownPose = 0.75;
    public static double kMiddlePose = 0.6;
    public static  double kUpPose = 0.45;


    //Hardware
    private final Servo servo;
    private final Servo servo2;

    //Helpers
    private final Telemetry telemetry;

    public Ramp(HardwareMap hw, Telemetry telemetry) {
        servo = hw.get(Servo.class, "RampMotor");
        servo2 = hw.get(Servo.class, "Ramp2Servo");

        servo.setDirection(Servo.Direction.REVERSE);




        this.telemetry = telemetry;

    }

    public Command up() {
        return Commands.run(
                ()-> {
                    servo.setPosition(kUpPose);
                    servo2.setPosition(kUpPose);
                }


        );
    }
    public Command middle() {
        return Commands.run(
                ()-> {
                    servo.setPosition(kMiddlePose);
                    servo2.setPosition(kMiddlePose);
                }

        );
    }
    public Command down() {
        return Commands.run(
                ()-> {
                    servo.setPosition(kDownPose);
                    servo2.setPosition(kDownPose);
                }

        );
    }

}
