package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Commands.AnalogTurretCommand;
import org.firstinspires.ftc.teamcode.Libs.Commands;

public abstract class TeleOp extends RobotBase {
    public static Pose startPose;

    @com.qualcomm.robotcore.eventloop.opmode.TeleOp(group = "Blue")
    public static class TeleOpBlue extends TeleOp {
        @Override
        public void initialize() {
            super.initialize();
            setBlueAlliance();
            if (startPose == null) {
                drive.getFollower().setPose(new Pose(0, 0));
            } else drive.getFollower().setPose(startPose);
        }
    }

    @com.qualcomm.robotcore.eventloop.opmode.TeleOp(group = "Red")
    public static class TeleOpRed extends TeleOp {
        @Override
        public void initialize() {
            super.initialize();
            setRedAlliance();
            if (startPose == null) drive.getFollower().setPose(new Pose(0, 0));
            else drive.getFollower().setPose(startPose);
        }
    }

    @Override
    protected void configureCommands() {

        // Defaults

        drive.setDefaultCommand(drive.driveWithGamepad(gamepad1));
//        turret.setDefaultCommand(visionAlign(() -> 0));
        turret.setDefaultCommand(turretTrack());
        ramp.setDefaultCommand(ramp.up());
        intake.setDefaultCommand(intake.in());


        // Gamepad 1

        commandGamepad1.back().whenPressed(drive.setForward());
//        commandGamepad1.back().whenPressed(Commands.runOnce(this::setRedAlliance));
//        commandGamepad1.start().whenPressed(Commands.runOnce(this::setBlueAlliance));
        commandGamepad1.leftBumper().whileHeld(IntakeOut());

        commandGamepad1.dpadUp().whenPressed(ramp.up());
        commandGamepad1.dpadDown().whenPressed(ramp.down());
        commandGamepad1.dpadLeft().whenPressed(ramp.middle());
        commandGamepad1.rightBumper().whileHeld(AutoShoot());


        // Gamepad 2
        commandGamepad2.y().whenPressed(Commands.runOnce(vision::toggleHiveTarget));
        commandGamepad2.rightBumper().whileHeld(shooter.setRPM(-6000));
        commandGamepad2.leftBumper().whileHeld(
                Commands.parallel(
                        shooter.setRPM(1900),
                        new AnalogTurretCommand(turret, gamepad2)
                ));
        commandGamepad2.x().whileHeld(feeder.in());
    }
}
