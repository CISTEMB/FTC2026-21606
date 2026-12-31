package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Subsystems.Vision.blueAudienceCell;
import static org.firstinspires.ftc.teamcode.Subsystems.Vision.blueScoringCell;
import static org.firstinspires.ftc.teamcode.Subsystems.Vision.redAudienceCell;
import static org.firstinspires.ftc.teamcode.Subsystems.Vision.redScoringCell;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.FunctionalCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Libs.Commands;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Drawing;
import org.firstinspires.ftc.teamcode.Subsystems.Vision;

@Configurable
public class Drive extends SubsystemBase {
    public static double kSlowModeMulti = .5;
    private final Follower follower;
    private final Telemetry telemetry;
    protected Vision vision;
    private final InterpLUT rpmLookup = new InterpLUT();
    private boolean isRedAlliance = true;
    private boolean targetAudienceSide = true;

    private double headingOffset_Rad = 0.0;

    public Drive(HardwareMap hw, Telemetry telemetry) {
        this.follower = Constants.create(hw);
        this.telemetry = telemetry;

        //Lookup table values
        rpmLookup.add(-100, 0);
        rpmLookup.add(24.2, 1400);
        rpmLookup.add(32.2, 1905);
        rpmLookup.add(33.5, 1910);
        rpmLookup.add(47.86, 1910);
        rpmLookup.add(49.31, 1900);
        rpmLookup.add(59.022, 2010);
        rpmLookup.add(67.554, 1920);
        rpmLookup.add(68.693, 1975);
        rpmLookup.add(75.64, 2065);
        rpmLookup.add(82.204, 2225);
        rpmLookup.add(1000, 2225);
        rpmLookup.createLUT();
    }

    public void setAlliance(boolean isRed) {
        this.isRedAlliance = isRed;
        this.targetAudienceSide = isRed;
    }

    public Pose getActiveTarget() {
        if (isRedAlliance) {
            return targetAudienceSide ? redAudienceCell : redScoringCell;
        } else {
            return targetAudienceSide ? blueAudienceCell : blueScoringCell;
        }
    }

    public double getTargetDistance() {
        if (this != null && getFollower() != null) {
            Pose robot = getFollower().pose();
            Pose target = getActiveTarget();
            if (robot != null && target != null) {
                target.distance(robot);
            }
        }
        return 0;
    }

    public double getShooterRPM() {
        double distance = getTargetDistance();
        if (0 <= distance && distance <= 150) {
            return rpmLookup.get(distance);
        }
        return 0;
    }

    public Follower getFollower() {
        return follower;
    }

    public com.pedropathing.math.Pose getPose() {
        return follower.pose();
    }

    public Command setPose(com.pedropathing.math.Pose pose) {
        return Commands.runOnce(() -> follower.setPose(pose));
    }

    public void setHeadingOffset(double radians) {
        headingOffset_Rad = radians;
    }

    @Override
    public void periodic() {
        follower.update();
        Drawing.drawDebug(follower);
    }

    public Command setForward() {
        return Commands.runOnce(() -> follower.setHeading(Math.toRadians(0)));
    }

    public Command driveWithGamepad(Gamepad gamepad) {
        return new FunctionalCommand(
                () -> {
                }, // init
                () -> {   // execute
                    double forward = -gamepad.left_stick_y;
                    double strafe = -gamepad.left_stick_x;
                    double turn = -gamepad.right_stick_x;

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
                        forward *= kSlowModeMulti;
                        strafe *= kSlowModeMulti;
                        turn *= kSlowModeMulti;
                    }

                    double robotHeading = follower.pose().heading();

                    DrivePowers powers = ManualDrive.fieldCentric(
                            forward,
                            strafe,
                            turn,
                            robotHeading
                    );

                    follower.manual(powers);

                    telemetry.addData("Drive: SlowMode", slowMode);
                    telemetry.addData("Drive: Position", follower.pose());
                    telemetry.addData("Drive: TargetDistance", getTargetDistance());
                    telemetry.addData("Drive: ShooterRPM", getShooterRPM());
                    telemetry.addData("Drive: Alliance", isRedAlliance ? "RED" : "BLUE");
                    telemetry.addData("Drive: TargetCell", targetAudienceSide ? "AUDIENCE" : "SCORING");
                },
                (interrupted) -> follower.manual(0, 0, 0), // end
                () -> false, // isFinished
                this
        );
    }
}
