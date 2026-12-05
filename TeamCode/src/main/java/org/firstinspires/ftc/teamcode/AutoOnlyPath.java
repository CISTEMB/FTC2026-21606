package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import org.firstinspires.ftc.teamcode.Libs.Commands;

public abstract class AutoOnlyPath extends AutoBase {

    @Autonomous(name = "AutoPath Red", group = "Autonomous")
    public static class RedAuto extends AutoOnlyPath {
        @Override
        public void initialize() {
            super.initialize();
            setRedAlliance();
            drive.getFollower().setPose(start);
        }
    }

    @Autonomous(name = "AutoPath Blue", group = "Autonomous")
    public static class BlueAuto extends AutoOnlyPath {
        @Override
        public void initialize() {
            super.initialize();
            setBlueAlliance();
            drive.getFollower().setPose(start);
        }
    }


    public final Pose start = flipPose(62.9157, 130.8457, 90);
    private final Pose path1End = flipPose(9.0457, 106.0675, 180);
    private final Pose path1Control1 = flipPose(67.5696, 104.1661, 0);

    public Path path1() {
        return Paths.curve(start, path1Control1, path1End).linear(start, path1End);
    }

    @Override
    protected void configureCommands() {
        // Schedule the autonomous routine
        schedule(
            Commands.sequence(
                new WaitUntilCommand(this::isStarted),
                new FollowPathCommand(drive.getFollower(), path1())
            )
        );
    }
}
