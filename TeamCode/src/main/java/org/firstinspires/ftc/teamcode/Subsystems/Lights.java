package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Hardware.GoBildaRGBIndicator;

public class Lights extends SubsystemBase {
    //Hardware
    private final GoBildaRGBIndicator left;
    private final GoBildaRGBIndicator right;

    //Helpers
    private final Telemetry telemetry;

    public Lights(HardwareMap hw, Telemetry telemetry) {
        left = new GoBildaRGBIndicator(hw, "LeftRGB");
        right = new GoBildaRGBIndicator(hw, "RightRGB");

        this.telemetry = telemetry;
    }

    public Command run(Vision vision, Intake intake) {
        return Commands.run(() -> {
            int ballCount = intake.getBallCount();
            boolean isAligned = vision.isValid() && vision.isAligned();

            // Ball count
            if (intake.isFull()) {
                left.set(GoBildaRGBIndicator.Color.Green);
            } else if (ballCount == 3) {
                left.set(GoBildaRGBIndicator.Color.Yellow);
            } else if (ballCount == 2) {
                left.set(GoBildaRGBIndicator.Color.Azure);
            } else if (ballCount == 1) {
                left.set(GoBildaRGBIndicator.Color.White);
            } else {
                left.set(GoBildaRGBIndicator.Color.Off);    // Empty
            }

            // Vision Alignment & Alliance Pipeline
            if (isAligned) {
                right.set(GoBildaRGBIndicator.Color.Green); // on target
            } else if (vision.isValid()) {
                int pipeline = vision.pipeline();
                if (pipeline == Vision.Pipeline.kRedOnly.pipeline) {
                    right.set(GoBildaRGBIndicator.Color.Red);
                } else if (pipeline == Vision.Pipeline.kBlueOnly.pipeline) {
                    right.set(GoBildaRGBIndicator.Color.Blue);
                } else {
                    right.set(GoBildaRGBIndicator.Color.Off);
                }
            } else {
                right.set(GoBildaRGBIndicator.Color.Off);
            }
        }, this);
    }
}
