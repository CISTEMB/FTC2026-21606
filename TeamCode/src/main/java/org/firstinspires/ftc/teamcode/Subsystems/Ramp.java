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
    public static  final double kDownPose = 0.0;
    public static final double kMiddlePose = 0.25;
    public static  final double kUpPose = 0.5;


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
