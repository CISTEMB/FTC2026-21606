package org.firstinspires.ftc.teamcode.Subsystems;

import static java.lang.Math.tan;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Libs.Commands;


public class Vision extends SubsystemBase {
    public enum Pipeline {
        kBlueOnly(1),
        kRedOnly(2),
        kBoth(3);

        public final int pipeline;
        private Pipeline(int pipeline) {
            this.pipeline = pipeline;
        }
    }


    // Hardware

    private final Limelight3A limelight;


    // State

    private final InterpLUT rpmLookup = new InterpLUT();
    private LLResult lastResult;
    private final Telemetry telemetry;




    public Vision(HardwareMap hw, Telemetry telemetry) {
        limelight = hw.get(Limelight3A.class, "limelight");
        limelight.start();
        limelight.pipelineSwitch(Pipeline.kBoth.pipeline);

        // Lookup values
        rpmLookup.add(-100,0);

        rpmLookup.add(24.2, 1400);
        rpmLookup.add(32.2, 1905);
        rpmLookup.add(33.5, 1910);
        rpmLookup.add(34.2, 1905);
        rpmLookup.add(35.01, 1905);
        rpmLookup.add(38.01, 1915);
        rpmLookup.add(40.4, 1920);
        rpmLookup.add(42.8, 1930);
        rpmLookup.add(44.7, 1940);
        rpmLookup.add(54.93, 2100);

        rpmLookup.add(1000,0);

        rpmLookup.createLUT();
        this.telemetry = telemetry;
    }

    public void setPipeline(Pipeline pipeline) {
        limelight.pipelineSwitch(pipeline.pipeline);
    }

    public boolean isValid() {
        return lastResult != null && lastResult.isValid();
    }

    public int pipeline(){
        if (!isValid()){
            return 1;
        }
        return lastResult.getPipelineIndex();
    }
    public double getHorizontalAngle() {
        if (isValid()) {
            return lastResult.getTx();
        }

        return 0;
    }

    public double getTargetDistance() {
        if (!isValid()) {
            return 0;
        }

        double h2 = 53.5;
        double h1 = 14.993;
        double a2 = 45;
        double a1 = lastResult.getTy();
        double d = (h2 - h1) / tan((a1 + a2) * 0.017453292519943295);

        return d;
    }

    public double getShooterRPM() {
        double distance = getTargetDistance();

        if (isValid()) {
            if (0<=distance && distance<=150) {
                return rpmLookup.get(distance);
            }
        }

        return 0;
    }

    public boolean isAligned() {
        if(isValid()) {
            return Math.abs(getHorizontalAngle()) < 2.5;
        }

        return false;
    }

    public Command waitForAlignment() {
        return Commands.waitUntil(this::isAligned);
    }

    @Override
    public void periodic() {
        //Limelight Data
        lastResult = limelight.getLatestResult();
        telemetry.addData("Vision:Raw:isValid", lastResult.isValid());
        telemetry.addData("Vision:Raw:Pipeline", lastResult.getPipelineIndex());
        telemetry.addData("Vision:TargetDistance", getTargetDistance());
        telemetry.addData("Vision:ShooterRPM", getShooterRPM());
        telemetry.addData("Vision:Aligned", isAligned());
        telemetry.addData("Vision:Horizontal Angle", getHorizontalAngle());
        telemetry.addData("Vision:Pipeline", pipeline());
    }
}