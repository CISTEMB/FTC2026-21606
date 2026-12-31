package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.Libs.Commands;

public abstract class Auto extends AutoBase {

    protected boolean startOnAudienceSide = true;

    @Autonomous(group = "Red", name = "RedAuto", preselectTeleOp = "TeleOpRed")
    public static class RedAuto extends Auto {
        @Override
        public void initialize() {
            setRedAlliance();
            super.initialize();
            selectStartingSide();
        }
    }

    @Autonomous(group = "Blue", name = "BlueAuto", preselectTeleOp = "TeleOpBlue")
    public static class BlueAuto extends Auto {
        @Override
        public void initialize() {
            setBlueAlliance();
            super.initialize();
            selectStartingSide();
        }
    }

    protected void selectStartingSide() {
        boolean visionDetected = false;

        while (!isStarted() && !isStopRequested()) {
            if (!visionDetected) {
                // Auto-detect starting side using Limelight pose
                LLResult result = vision.getLatestResult();
                if (result != null && result.isValid() && result.getBotposeTagCount() > 0) {
                    Pose3D camPose = result.getBotpose_MT2();
                    if (camPose != null) {
                        double fieldX = camPose.getPosition().toUnit(DistanceUnit.INCH).x + 72.0;
                        startOnAudienceSide = (fieldX < 72.0);
                        visionDetected = true;
                    }
                }
            }

            telemetry.addData("Alliance", isRed ? "Red" : "Blue");
            telemetry.addData("Starting Side", startOnAudienceSide ? "Audience" : "Scoring");
            telemetry.update();
        }
    }

    public final Pose start = flipPose(55.3807, 8.728, 90);
    private final Pose point1 = flipPose(9.3954, 8.544, 270);
    private final Pose point1Control1 = flipPose(23.5308, 45.4027, 0);
    private final Pose point1Control2 = flipPose(15.1582, 17.7275, 0);
    private final Pose point2Start = flipPose(9.3954, 8.544, 270);
    private final Pose point2 = flipPose(56.879, 109.7323, 270);
    private final Pose point2Control1 = flipPose(72.2637, 51.9862, 0);
    private final Pose point2Control2 = flipPose(55.963, 23.2042, 0);
    private final Pose point3Start = flipPose(56.879, 109.7323, 270);
    private final Pose point3 = flipPose(46.2765, 124, 90);
    private final Pose point4Start = flipPose(46.2765, 124, 90);
    private final Pose point4 = flipPose(56.8275, 110.1971, 270);
    private final Pose point5 = flipPose(9.1452, 109.8786, -179.6173);

    public Path startToGarden() {
        return Paths.curve(start, point1Control1, point1Control2, point1).linear(start, point1);
    }

    public Path gardenToShoot() {
        return Paths.curve(point2Start, point2Control1, point2Control2, point2).linear(point2Start, point2);
    }

    public Path shootToFlower() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path flowerToShoot() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path shootToPark() {
        return Paths.line(point4, point5).tangent();
    }

    private Command AudienceAutoCommand() {
        return Commands.sequence(
                shootForSeconds(2.5),
                Commands.deadline(
                        Commands.sequence(
                                new FollowPathCommand(drive.getFollower(), startToGarden()),
                                new WaitCommand(750)
                        ),
                        intake.in()
                ),
                new FollowPathCommand(drive.getFollower(), gardenToShoot()),
                shootForSeconds(2.5),
                Commands.deadline(
                        Commands.sequence(
                                new FollowPathCommand(drive.getFollower(), shootToFlower()),
                                new WaitCommand(750)
                        ),
                        intake.in(),
                        ramp.down()
                ),
                new FollowPathCommand(drive.getFollower(), gardenToShoot()),
                shootForSeconds(2.5),
                new FollowPathCommand(drive.getFollower(), shootToPark())
        );
    }

    private Command ScoringAutoCommand() {
        return Commands.sequence(
                shootForSeconds(2.5),
                Commands.deadline(
                        Commands.sequence(
                                new FollowPathCommand(drive.getFollower(), shootToFlower()),
                                new WaitCommand(750)
                        ),
                        intake.in(),
                        ramp.down()
                ),
                new FollowPathCommand(drive.getFollower(), flowerToShoot()),
                shootForSeconds(3),
                new FollowPathCommand(drive.getFollower(), shootToPark())
        );
    }

    @Override
    protected void configureCommands() {
        schedule(
                Commands.sequence(
                        new WaitUntilCommand(this::isStarted),
                        Commands.parallel(
                                visionAlign(() -> 1000),
                                new ConditionalCommand(
                                        AudienceAutoCommand(),
                                        ScoringAutoCommand(),
                                        () -> startOnAudienceSide
                                )
                        )
                )
        );
    }

    private Command shootForSeconds(double seconds) {
        return Commands.race(
                AutoShoot(),
                new WaitCommand((long) (seconds * 1000))
        );
    }
}
