package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.field.Style;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Commands.AnalogTurretCommand;
import org.firstinspires.ftc.teamcode.Commands.AutoAlignRyan;
import org.firstinspires.ftc.teamcode.Libs.Commands;
import org.firstinspires.ftc.teamcode.pedro.Drawing;

@Configurable
public abstract class TeleOp extends RobotBase {
    public static Pose startPose;

    @com.qualcomm.robotcore.eventloop.opmode.TeleOp(group = "Blue")
    public static class TeleOpBlue extends TeleOp {
        @Override
        public void initialize() {
            super.initialize();
            setBlueAlliance();
            if (startPose == null) drive.getFollower().setPose(new Pose(0, 0));
            else drive.getFollower().setPose(startPose);
        }
    }

    @com.qualcomm.robotcore.eventloop.opmode.TeleOp(group = "Red")
    public static class TeleOpRed extends TeleOp {
        @Override
        public void initialize() {
            super.initialize();
            setRedAlliance();
            drive.setPose(new Pose(55.3807, 8.728, 90));
        }
    }

    @Override
    protected void configureCommands() {

        // Defaults
        drive.setDefaultCommand(drive.driveWithGamepad(gamepad1));
        turret.setDefaultCommand(turretTrack());
        ramp.setDefaultCommand(ramp.up());
        intake.setDefaultCommand(intake.in());
        feeder.setDefaultCommand(feeder.stall());
        lights.setDefaultCommand(lights.run(vision, intake));


        // Gamepad 1
        commandGamepad1.back().whenPressed(drive.setForward());
        commandGamepad1.start().whenPressed(drive.setPose(new Pose(70.75,70.75,Math.toRadians(270))));
        commandGamepad1.leftBumper().whileHeld(IntakeOut());
        commandGamepad1.dpadUp().whenPressed(ramp.up());
        commandGamepad1.dpadDown().whenPressed(ramp.down());
        commandGamepad1.dpadLeft().whenPressed(ramp.middle());
        commandGamepad1.rightBumper().whileHeld(AutoShoot());


        // Gamepad 2
        commandGamepad2.dpadUp().whenPressed(hood.up());
        commandGamepad2.dpadLeft().whenPressed(hood.middle());
        commandGamepad2.dpadDown().whenPressed(hood.down());
        commandGamepad2.back().whenPressed(Commands.runOnce(this::setRedAlliance));
        commandGamepad2.start().whenPressed(Commands.runOnce(this::setBlueAlliance));
        //commandGamepad2.y().whenPressed(Commands.runOnce(vision::toggleHiveTarget));
        //commandGamepad2.rightBumper().whileHeld(shooter.setRPM(-6000));
        commandGamepad2.leftBumper().whileHeld(
                Commands.parallel(
                        shooter.setRPM(2000),
                        new AnalogTurretCommand(turret, gamepad2)
                ));
        //commandGamepad2.x().whileHeld(feeder.in());
        commandGamepad2.a().whenPressed(turret.setTurretAngle(0));
        commandGamepad2.x().whenPressed(turret.setTurretAngle(90));
        commandGamepad2.b().whenPressed(turret.setTurretAngle(-135));
        commandGamepad2.y().whenPressed(turret.setTurretAngle(180));
        commandGamepad2.rightBumper().whenPressed(turret.setTurretSomeDegrees());

        commandGamepad1.a().whileHeld(new AutoAlignRyan(() -> isRed, drive, joinedTelemetry));

    }
}
