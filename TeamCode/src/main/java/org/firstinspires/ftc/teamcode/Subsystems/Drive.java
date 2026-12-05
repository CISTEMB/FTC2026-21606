package org.firstinspires.ftc.teamcode.Subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.FunctionalCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Libs.Commands;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Drive extends SubsystemBase {
    private final Follower follower;
    private final Telemetry telemetry;
    private double headingOffset_Rad = 0.0;

    public Drive(HardwareMap hw, Telemetry telemetry) {
        this.follower = Constants.create(hw);
        this.telemetry = telemetry;
    }

    public Follower getFollower() {
        return follower;
    }

    public void setHeadingOffset(double radians) {
        headingOffset_Rad = radians;
    }

    @Override
    public void periodic() {
        follower.update();
    }

    public Command setForward() {
        return Commands.runOnce(() -> follower.setHeading(Math.toRadians(90)));
    }

    public Command driveWithGamepad(Gamepad gamepad) {
        return new FunctionalCommand(
                () -> {}, // init
                () -> {   // execute
                    double forward = -gamepad.left_stick_y;
                    double strafe = -gamepad.left_stick_x;
                    double turn = -gamepad.right_stick_x;

                    // Deadband to prevent drift spinning
                    if (Math.abs(forward) < 0.05) forward = 0;
                    if (Math.abs(strafe) < 0.05) strafe = 0;
                    if (Math.abs(turn) < 0.05) turn = 0;

                    // scaling for smoother fine control
                    forward *= Math.abs(forward);
                    strafe *= Math.abs(strafe);
                    turn *= Math.abs(turn);

                    // Deadband to prevent drift spinning
                    if (Math.abs(forward) < 0.05) forward = 0;
                    if (Math.abs(strafe) < 0.05) strafe = 0;
                    if (Math.abs(turn) < 0.05) turn = 0;

                    boolean slowMode = gamepad.right_trigger > 0.5;
                    if (slowMode) {
                        forward *= 0.25;
                        strafe *= 0.25;
                        turn *= 0.15;
                    }

                    double robotHeading = follower.pose().heading();

                    DrivePowers powers = ManualDrive.fieldCentric(
                            strafe,
                            forward,
                            turn,
                            robotHeading
                    );

                    follower.manual(powers);

                    telemetry.addData("Drive: SlowMode", slowMode);
                    telemetry.addData("Position", follower.pose());
                },
                (interrupted) -> follower.manual(0, 0, 0), // end
                () -> false, // isFinished
                this
        );
    }
}
